"""Explicit, interruptible PickDock cycles owned by the ROS executor.

Preparing services does not move or enable hardware. A run token prevents a
late Go startup response from restarting a canceled cycle.
"""

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time
import uuid

import cv2
import numpy as np
from rclpy.task import Future
from std_srvs.srv import SetBool
from robotending_core.vision.target_tag import TargetTag
from .motion import ARM, tag_observation
from .handling_geometry import (TAG_CAD, LIFT, RETRACT, search_from_record, downward_view, tag_mount,
                                board_observation, grip_pose, look_pose, TabletopMismatch, tabletop_pose, tcp, inverse)
from .handling_motion import HandlingMotion
from .handling_scene import HandlingScene
from .handling_view import HandlingView, TagsMissing
from .handling_settings import HandlingSettings
from .handling_entry import Entry


KINDS = {"pickup_test": ("fixture", "fixture"), "collect": ("fixture", "output_tray"),
         "feed": ("input_tray", "fixture")}


class Handling:
    def __init__(self, owner):
        self.owner = owner
        self.motion, self.scene = HandlingMotion(self), HandlingScene(self)
        self.settings = HandlingSettings()
        self.speed_deg_s = None
        self.view = HandlingView(self)
        self.tag_turns = None
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="handling-geometry")
        self.active = self.canceled = False
        self.kind = self.stage = self.label = self.error = self.run_id = ""
        self.waiters, self.handles = [], []
        self.pending_goals = set()
        self.prepared_at = 0.
        self.camera = None
        self.running = None
        self.expect_rviz = False
        root = Path(os.getenv("XDG_STATE_HOME", str(Path.home()/".local/state")))
        self.payload_file = root/"rebotarm-desktop/handling-payload.json"
        self.loaded = False

    def state(self):
        return dict(active=self.active, kind=self.kind, stage=self.stage, label=self.label,
                    error=self.error, runId=self.run_id, speedDegS=self.speed_deg_s)

    def set_stage(self, stage, label):
        self.stage, self.label = stage, label

    def configuration(self):
        vision = self.owner.vision
        config = vision.configuration
        return (vision.selected, vision.source, config.resolution.id if config else "")

    def precondition(self):
        o = self.owner
        if o.mode not in {"hold", "rviz"} or time.monotonic()-o.joints_at > .25:
            raise ValueError("请先使能机械臂并等待实时关节反馈")
        if "finger_left" not in o.joints or not math.isfinite(o.joints["finger_left"]):
            raise ValueError("未收到夹爪位置反馈")
        if self.configuration()[1:] != ("gripper_camera_optical_frame", "480p") or abs(o.size-40.) > .01:
            raise ValueError("取放需要夹爪相机 480p 和 40 mm AprilTag")
        if not o.vision.current(o.vision.tags, age=.5): raise ValueError("相机实时图像中断")

    def prepare(self, request):
        if request.get("kind") not in KINDS: raise ValueError("无效取放任务")
        _, busy = self.owner.availability(time.monotonic())
        if self.active or busy or self.handles or self.pending_goals: raise ValueError("机械臂仍有未结束的任务")
        self.precondition()
        history = [(stamp, q) for stamp, q in self.owner.joint_history if time.monotonic()-stamp <= .4]
        if (len(history) < 3 or history[-1][0]-history[0][0] < .15
                or np.max(np.ptp([q for _, q in history], axis=0)) > math.radians(.15)):
            raise ValueError("请先等待机械臂静止后启动取放")
        if self.payload_file.exists():
            raise ValueError("上次夹持尚未确认释放。请先安放夹具并张开夹爪，再使用 cycle_reset 确认恢复")
        self.kind, self.run_id = request["kind"], str(uuid.uuid4())
        self.active, self.canceled, self.error, self.loaded = True, False, "", False
        self.expect_rviz = False
        self.running = None
        self.tag_turns = None
        self.speed_deg_s = None
        self.prepared_at = time.monotonic()
        self.camera = self.configuration()
        self.set_stage("preparing", "准备取放服务")
        return self.state()

    def begin(self, request):
        if not self.active or self.canceled or request.get("runId") != self.run_id or self.stage != "preparing":
            raise ValueError("取放准备已取消或过期")
        self.precondition()
        self.set_stage("starting", "读取标定位置")
        self.running = self.owner.executor.create_task(self.run)
        return self.state()

    def stop(self, reason="", run_id=None):
        if run_id is not None and run_id != self.run_id: return self.state()
        if not self.active: return self.state()
        self.canceled = True
        self.error = reason
        self.set_stage("stopping", "停止中")
        for handle in tuple(self.handles): handle.cancel_goal_async()
        for future, _, _ in tuple(self.waiters):
            if not future.done(): future.set_exception(ValueError(reason or "任务已取消"))
        self.owner.halt()
        return self.state()

    def poll(self, now):
        if not self.active: return
        if not self.canceled:
            if self.stage == "preparing" and now-self.prepared_at > 90:
                self.stop("取放服务准备超时")
            elif self.stage != "preparing":
                try:
                    self.precondition()
                    if self.expect_rviz and self.owner.mode != "rviz": raise ValueError("机械臂已退出取放控制模式")
                    if self.configuration() != self.camera: raise ValueError("取放期间相机配置已改变")
                    if self.loaded and not .0185 <= self.owner.joints["finger_left"] <= .0215:
                        raise ValueError("夹持开口改变，已停止移动")
                except ValueError as error: self.stop(str(error))
        for future, deadline, sleeping in tuple(self.waiters):
            if not future.done() and now >= deadline:
                if sleeping: future.set_result(None)
                else: future.set_exception(TimeoutError("取放服务或动作响应超时"))
            if future.done(): self.waiters.remove((future, deadline, sleeping))
        if (self.canceled and not self.handles and not self.pending_goals and (self.running is None or self.running.done())
                and self.owner.mode in {"hold", "disabled", "read_only", "fault"}):
            self.active = False
            self.set_stage("error" if self.error else "canceled", "任务已停止" if self.error else "已取消")

    async def wait(self, source, seconds):
        if self.canceled: raise ValueError("任务已取消")
        result = Future(executor=self.owner.executor)
        self.waiters.append((result, time.monotonic()+seconds, False))
        def finish(call):
            if result.done(): return
            try: result.set_result(call.result())
            except Exception as error: result.set_exception(error)
        source.add_done_callback(finish)
        answer = await result
        if self.canceled: raise ValueError("任务已取消")
        return answer

    async def pause(self, seconds):
        if self.canceled: raise ValueError("任务已取消")
        future = Future(executor=self.owner.executor)
        self.waiters.append((future, time.monotonic()+seconds, True))
        await future
        if self.canceled: raise ValueError("任务已取消")

    async def compute(self, operation, *args):
        return await self.wait(self.worker.submit(operation, *args), 20)

    async def action(self, client, goal, seconds, *, interrupt=None):
        if not client.server_is_ready(): raise ValueError("动作服务尚未连接")
        token = self.run_id
        sent = client.send_goal_async(goal)
        self.pending_goals.add(sent)
        accepted = Future(executor=self.owner.executor)
        def late(call):
            self.pending_goals.discard(call)
            try:
                handle = call.result()
                result = None
                if handle.accepted:
                    self.handles.append(handle)
                    result = handle.get_result_async()
                    def done(_):
                        self.handles[:] = [item for item in self.handles if item is not handle]
                    result.add_done_callback(done)
                    if self.canceled or token != self.run_id or not self.active:
                        handle.cancel_goal_async()
                # Jazzy ClientGoalHandle implements equality but is unhashable.
                # Keep the handle and its result together in this action's
                # future, including responses arriving after cancellation.
                accepted.set_result((handle, result))
            except Exception as error:
                accepted.set_exception(error)
        sent.add_done_callback(late)
        handle, result = await self.wait(accepted, 5)
        if not handle.accepted: raise ValueError("驱动拒绝了取放动作")
        interrupted = False
        if interrupt is not None:
            deadline = time.monotonic()+seconds
            while not result.done():
                if interrupt():
                    cancellation = await self.wait(handle.cancel_goal_async(), 2)
                    interrupted = bool(cancellation.goals_canceling)
                    if not interrupted and not result.done():
                        raise ValueError("视觉停止请求未被驱动确认")
                    seconds = 5
                    break
                if time.monotonic() >= deadline: raise TimeoutError("取放动作响应超时")
                await self.pause(.04)
        answer = await self.wait(result, seconds)
        if interrupted and answer.status == 5: return None
        if answer.status != 4: raise ValueError("取放动作未成功完成")
        return answer.result

    def payload(self, present):
        if present:
            self.payload_file.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.payload_file.with_suffix(".tmp")
            temporary.write_text(json.dumps({"runId": self.run_id, "kind": self.kind, "unreleased": True}))
            temporary.replace(self.payload_file)
        else:
            self.payload_file.unlink(missing_ok=True)

    def reset(self):
        if (self.active or self.handles or self.pending_goals or self.owner.mode not in {"disabled", "read_only"}
                or time.monotonic()-self.owner.joints_at > .25
                or self.owner.joints.get("finger_left", 0) < .0275):
            raise ValueError("先安放夹具、完全张开夹爪并失能，才能清除未释放记录")
        # No motion and no guessed replacement pose. Next setup overwrites only
        # this feature's bodies; remove its old attachment on the next scene setup.
        self.payload(False)
        self.loaded = False
        return {"accepted": True}

    async def observe(self, *, pair=True, tag_id=2, timeout=3, require_level=False):
        end, samples, previous_stamp = time.monotonic()+timeout, [], None
        last_error = ValueError("未检测到对应 AprilTag")
        decoded = False
        mounting = None
        while time.monotonic() < end:
            await self.pause(.08)
            o, frame = self.owner, self.owner.vision.tags
            if not o.vision.current(frame, age=.25): continue
            stamp = o.vision.stamp(frame.header)
            if stamp == previous_stamp: continue
            previous_stamp = stamp
            try:
                if not self.view.seen((0, 2) if pair else (tag_id,)):
                    raise TagsMissing("等待完整的 AprilTag 0/2" if pair else f"等待完整的 AprilTag {tag_id}")
                decoded = True
                observed_at = o.recent_stamp(frame.header.stamp)
                history = [(t, q) for t, q in o.joint_history if time.monotonic()-.4 <= t]
                if len(history) < 3 or np.max(np.ptp([q for _, q in history], axis=0)) > math.radians(.15):
                    raise ValueError("等待机械臂静止")
                at, joints = min(history, key=lambda item: abs(item[0]-observed_at))
                if abs(at-observed_at) > .08: raise ValueError("图像与关节反馈时间不一致")
                if pair:
                    relative, _, turns = board_observation(frame, o.focal)
                else:
                    if self.tag_turns is None: raise ValueError("请先通过双 Tag 确认标记安装方向")
                    rotation, position, _ = tag_observation(frame, TargetTag("25h9", tag_id), at, 40., o.focal)
                    relative = np.eye(4); relative[:3, :3], relative[:3, 3] = rotation, position
                    relative = relative@np.linalg.inv(tag_mount(tag_id, self.tag_turns[tag_id]))
                    turns = self.tag_turns
                camera, basis, _, _ = o.snapshot_model.camera(joints)
                base = np.eye(4); base[:3, :3], base[:3, 3] = basis, camera
                ids = (0, 2) if pair else (tag_id,)
                raw = base@relative
                board, tilt = tabletop_pose(raw, base, frame, ids, turns, o.focal, require_level=require_level)
                if samples and (np.linalg.norm(board[:3, 3]-samples[0][:3, 3]) > .003
                        or np.linalg.norm(cv2.Rodrigues(board[:3, :3]@samples[0][:3, :3].T)[0]) > math.radians(2)
                        or mounting != turns):
                    samples.clear()
                    raise ValueError("Tag 定位尚未稳定")
                samples.append(board)
                mounting = turns
                if len(samples) >= 4:
                    self.tag_turns = turns
                    self.observation = dict(frame="base_link", boardTransform=board.tolist(), tagIds=list(ids),
                        measuredTiltDeg=tilt, tabletopRefit=board is not raw,
                        observedAt=datetime.now(timezone.utc).isoformat())
                    return board
            except (ValueError, cv2.error) as error:
                last_error = error
                samples.clear()
        failure = TabletopMismatch if isinstance(last_error, TabletopMismatch) else ValueError
        raise failure(f"已识别 AprilTag，但定位未通过：{last_error}" if decoded else str(last_error))

    async def find(self, approximate, *, pair=True):
        required = (0, 2) if pair else (2,)
        async def locate_visible():
            try: await self.view.sample(required, timeout=.7)
            except TagsMissing: return None
            await self.view.center(required)
            self.set_stage("localizing", "验证 AprilTag 定位")
            try:
                return await self.observe(pair=pair)
            except TabletopMismatch:
                # Take one more view from above the current TCP while the jaws
                # are clear. MoveIt checks the Cartesian retreat before motion.
                self.set_stage("localizing", "抬高复测底座位置")
                raised = tcp(self.owner.snapshot_model, self.motion.q())[0]
                raised[2, 3] += .025
                await self.motion.move(raised, cartesian=True)
                await self.view.center(required)
                return await self.observe(pair=pair)
        self.set_stage("aligning", "底部关节对准标点")
        q = self.motion.q()
        direction = approximate.position[:2]
        if np.linalg.norm(direction) < .12: raise ValueError("标定点离机械臂基座过近")
        # joint1 rotates about base +Z; derive the current tool radial bearing
        # from FK rather than treating a camera-relative radar angle as joint1.
        tip = tcp(self.owner.snapshot_model, q)[0][:2, 3]
        if np.linalg.norm(tip) < .04:
            tip = self.owner.snapshot_model.camera(q)[1][:2, 2]
        angle = math.atan2(direction[1], direction[0])-math.atan2(tip[1], tip[0])
        angle = math.atan2(math.sin(angle), math.cos(angle))
        target = q.copy(); target[0] += angle
        low, high = self.owner.snapshot_limits[0]
        if not low <= target[0] <= high: raise ValueError("标点方向超出底部关节限位")
        await self.motion.move(target, base_only=True)
        board = await locate_visible()
        if board is not None:
            approximate.confirm(board)
            return board
        self.set_stage("raising", "抬高机械臂")
        raised = tcp(self.owner.snapshot_model, self.motion.q())[0]
        if approximate.board is not None:
            raised[2, 3] = max(raised[2, 3], approximate.board[2, 3]+.24)
            await self.motion.move(raised)
        else:
            # A hand-placed point supplies a bearing, not a measured table Z.
            # Raise from actual feedback before rotating the camera downward.
            target = None
            for lift in (.08, .06, .04):
                pose = raised.copy(); pose[2, 3] += lift
                try:
                    await self.compute(inverse, self.owner.snapshot_model,
                        self.motion.q(), pose, self.owner.snapshot_limits)
                    target = pose
                    break
                except ValueError: pass
            if target is None: raise ValueError("当前姿态无法抬高搜索，请调整初始姿态")
            await self.motion.move(target, cartesian=True)
        self.set_stage("searching", "寻找 AprilTag 0 和 2" if pair else "寻找目标底座 Tag 2")
        # Existing visibility is used immediately. Looking down is a bounded
        # recovery search, not a forced vertical view of the vertical Tag 0.
        board = await locate_visible()
        wrist_start = self.motion.q()
        for tilt in (8, 16, 24, 32, 48, 64):
            if board is not None: break
            try:
                pose = downward_view(self.owner.snapshot_model, wrist_start, tilt, self.owner.snapshot_limits)
                await self.compute(inverse, self.owner.snapshot_model,
                    self.motion.q(), pose, self.owner.snapshot_limits)
            except ValueError: continue
            await self.motion.move(pose, cartesian=True, interrupt=self.view.search_interrupt(required))
            board = await locate_visible()
        # A second, bounded search uses geometry only when a complete reachable
        # pose exists. An unreachable candidate never reaches the driver.
        for elevation in (.20, .16, .12):
            if board is not None or approximate.board is None: break
            target = None
            for inverted in (False, True):
                try:
                    target = await self.compute(inverse, self.owner.snapshot_model, self.motion.q(),
                        look_pose(approximate.board, self.owner.snapshot_model, elevation=elevation, inverted=inverted),
                        self.owner.snapshot_limits)
                    break
                except ValueError: pass
            if target is None: continue
            await self.motion.move(target, interrupt=self.view.search_interrupt(required))
            board = await locate_visible()
        if board is None: raise ValueError("低头搜索后仍未看清 AprilTag，已保持")
        approximate.confirm(board)
        return board

    def destination_clear(self, board):
        frame, o = self.owner.vision.tags, self.owner
        if not o.vision.current(frame, age=.25): raise ValueError("目标底座图像已过期")
        if not any(tag.id == 0 for tag in frame.detections): return
        rotation, position, _ = tag_observation(frame, TargetTag("25h9", 0),
            o.recent_stamp(frame.header.stamp), 40., o.focal)
        camera, basis, _, _ = o.snapshot_model.camera(self.motion.q())
        measured = camera+basis@position
        expected = (board@TAG_CAD[0])[:3, 3]
        if np.linalg.norm(measured-expected) < .06:
            raise ValueError("目标底座已有 Tag 0 夹具，不能覆盖放置")

    async def run(self):
        try:
            self.speed_deg_s = await self.compute(self.settings.load)
            records = await self.compute(self.owner.locations.store.load)
            source_key, destination_key = KINDS[self.kind]
            if source_key not in records or destination_key not in records:
                raise ValueError("取料测试只需标定夹具；收料或上料还需标定对应料盘")
            source = search_from_record(records[source_key])
            destination = search_from_record(records[destination_key])
            hints = {source_key: source.position, destination_key: destination.position}
            if any(records[key].get("source") != "manual-search" and records[key].get("camera") != self.camera[0]
                    for key in {source_key, destination_key}):
                raise ValueError("标定所用相机与当前相机不同")
            if source_key != destination_key and np.linalg.norm(source.position[:2]-destination.position[:2]) < .14:
                raise ValueError("源与目标底座重叠，请重新标定料盘")
            deadline = time.monotonic()+25
            while not (self.motion.ready() and self.scene.ready()):
                if time.monotonic() >= deadline: raise ValueError("MoveIt 或夹爪动作服务未就绪")
                await self.pause(.1)
            response = await self.wait(self.owner.service_clients["mode"].call_async(SetBool.Request(data=False)), 4)
            if not response.success: raise ValueError(response.message)
            await self.pause(.2)
            if self.owner.mode != "rviz": raise ValueError("未确认取放控制模式")
            self.expect_rviz = True
            if source.board is not None and destination.board is not None:
                await self.scene.setup(source.board, destination=destination.board if source_key != destination_key else None)
            else:
                await self.scene.search()
            source_reference = source
            source = await self.find(source_reference)
            fixes = {source_key: self.observation}
            if source_key != destination_key:
                destination = await self.find(destination, pair=False)
                self.destination_clear(destination)
                fixes[destination_key] = self.observation
                source = await self.find(source_reference)
                fixes[source_key] = self.observation
            if source_key != destination_key and np.linalg.norm(source[:3, 3]-destination[:3, 3]) < .14:
                raise ValueError("识别到的源与目标底座重叠，请重新标定料盘")
            self.set_stage("saving_location", "保存视觉标定位置")
            for key, fix in fixes.items():
                fix.update(camera=self.camera[0], resolution=self.camera[2], runId=self.run_id)
                measured = np.array(fix["boardTransform"])[:2, 3]
                prior = hints[key][:2]
                fix["correctionXYMm"] = ((measured - prior) * 1000).tolist()
                cross = prior[0]*measured[1] - prior[1]*measured[0]
                fix["bearingCorrectionDeg"] = math.degrees(math.atan2(cross, prior @ measured))
            try:
                await self.compute(self.owner.locations.store.save_visual_fixes, records, fixes)
            except Exception as error:
                raise ValueError(f"视觉定位写回 MySQL 失败：{error}") from error
            await self.scene.setup(source, destination=destination if source_key != destination_key else None)
            if source_key == destination_key: destination = source.copy()
            self.set_stage("opening", "完全张开夹爪")
            await self.motion.grip(.057)
            await self.view.center((0,))
            aligned = await self.observe(pair=False, tag_id=0, require_level=fixes[source_key]["tabletopRefit"])
            delta = aligned[:3, 3]-source[:3, 3]
            turn = np.linalg.norm(cv2.Rodrigues(aligned[:3, :3]@source[:3, :3].T)[0])
            if np.linalg.norm(delta) > .006 or turn > math.radians(3):
                raise ValueError("Tag 0 对准结果与双码位置不一致，已保持")
            source = await Entry(self, source).run()
            if source_key == destination_key: destination = source.copy()
            self.set_stage("gripping", "夹紧夹具")
            await self.scene.contacts(True)
            self.payload(True)  # Persist before closing: interrupted contact is unknown.
            await self.motion.grip(.035)
            self.loaded = True
            await self.scene.attach()
            self.set_stage("lifting", "抬起脱离定位凸台")
            await self.motion.move(grip_pose(source, LIFT), cartesian=True)
            self.set_stage("retracting", "向后缩回")
            retracted = grip_pose(source, LIFT)
            radial = retracted[:2, 3]/np.linalg.norm(retracted[:2, 3])
            retracted[:2, 3] -= radial*RETRACT
            await self.motion.move(retracted, cartesian=True)
            self.set_stage("returning", "返回原位" if self.kind == "pickup_test" else "移至目标料盘")
            await self.motion.move(grip_pose(destination, LIFT), cartesian=self.kind == "pickup_test")
            self.set_stage("placing", "竖直放回底座")
            await self.motion.move(grip_pose(destination), cartesian=True)
            self.set_stage("releasing", "松开夹具")
            self.loaded = False
            await self.motion.grip(.057)
            await self.scene.detach(destination)
            self.payload(False)
            self.set_stage("retreating", "抬起退出夹持槽")
            await self.motion.move(grip_pose(destination, LIFT), cartesian=True)
            await self.scene.contacts(False)
            self.owner.halt()
            self.active = False
            self.set_stage("complete", "取料测试完成" if self.kind == "pickup_test" else "收料完成" if self.kind == "collect" else "上料完成")
        except Exception as error:
            if not self.canceled: self.stop(str(error))

    def close(self):
        self.stop("操作节点关闭")
        self.worker.shutdown(wait=False, cancel_futures=True)
