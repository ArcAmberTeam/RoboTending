"""Measured PickDock entry with bounded, predicted near-field occlusion.

The top-access pockets cannot be entered through their front wall. Approach
above that wall, translate over the pockets, then insert. Loss of a marker is
never the closing trigger; the measured tool endpoint remains authoritative.
"""

import math
import time

import cv2
import numpy as np

from .handling_geometry import LIFT, TAG_CORNERS, grip_pose, tag_mount, tcp
from .handling_localization import POSE_BUDGET_M
from .handling_view import TagsMissing


class LocationChanged(ValueError):
    """Cancel the current plan and reacquire the workpiece before contact."""


def projections(model, joints, board, turns, focal, dock=None):
    camera, optical, _, _ = model.camera(joints)
    result = {}
    for identifier in (0, 2):
        support = dock if identifier == 2 and dock is not None else board
        tag = support@tag_mount(identifier, turns[identifier])
        world = TAG_CORNERS@tag[:3, :3].T+tag[:3, 3]
        points = (world-camera)@optical
        if np.min(points[:, 2]) <= .04:
            result[identifier] = (None, False)
            continue
        pixels = points[:, :2]/points[:, 2, None]*focal+[320, 240]
        facing = float(tag[:3, 2]@(camera-tag[:3, 3]))
        side = min(np.linalg.norm(pixels[(i+1)%4]-pixels[i]) for i in range(4))
        expected = (facing > .2*np.linalg.norm(camera-tag[:3, 3]) and side >= 24
                    and np.all(pixels >= [16, 16]) and np.all(pixels <= [624, 464]))
        result[identifier] = (pixels, bool(expected))
    return result


class Entry:
    def __init__(self, task, board):
        self.task, self.owner, self.board = task, task.owner, board.copy()
        self.dock = np.asarray(task.observation["dockTransform"])
        self.last_stamp = None
        self.deadline = time.monotonic()+100
        self.error = None

    async def image(self):
        deadline = min(self.deadline, time.monotonic()+.6)
        while time.monotonic() < deadline:
            await self.task.pause(.04)
            frame = self.owner.vision.tags
            if not self.owner.vision.current(frame, age=.3):
                raise ValueError("相机反馈中断，已停止入槽")
            stamp = self.owner.vision.stamp(frame.header)
            if stamp != self.last_stamp:
                self.last_stamp = stamp
                return frame
        raise ValueError("相机没有新画面，已停止入槽")

    async def verify_view(self):
        frame = await self.image()
        self.check(frame)

    def check(self, frame):
        if (not frame.frame_valid or frame.family != "25h9"
                or (frame.image_width, frame.image_height) != (640, 480)):
            raise ValueError("夹持画面无效，已停止入槽")
        observed_at = self.owner.recent_stamp(frame.header.stamp)
        history = [(stamp, q) for stamp, q in self.owner.joint_history if abs(stamp-observed_at) <= .08]
        if not history: raise ValueError("入槽图像与关节反馈时间不一致")
        joints = min(history, key=lambda item: abs(item[0]-observed_at))[1]
        model = self.owner.snapshot_model
        origin, optical, _, _ = model.camera(joints)
        expected = projections(model, joints, self.board,
                               self.task.tag_turns, self.owner.focal, self.dock)
        visible = set()
        for identifier, (pixels, _) in expected.items():
            tags = [tag for tag in frame.detections if tag.id == identifier]
            if not tags: continue
            if len(tags) != 1 or pixels is None:
                raise ValueError("AprilTag 与已锁定的夹持位置不一致")
            measured = np.array([(p.x, p.y) for p in tags[0].corners])
            if measured.shape != (4, 2) or not np.all(np.isfinite(measured)):
                raise ValueError("入槽图像缺少有效角点")
            rays = np.column_stack(((measured-[320.,240.])/self.owner.focal, np.ones(4))) @ optical.T
            rays /= np.linalg.norm(rays, axis=1)[:,None]
            support = self.dock if identifier == 2 else self.board
            mount = support @ tag_mount(identifier, self.task.tag_turns[identifier])
            corners = TAG_CORNERS @ mount[:3,:3].T + mount[:3,3]
            transverse = np.linalg.norm(np.cross(corners-origin, rays), axis=1)
            if np.any(transverse > 2*POSE_BUDGET_M):
                raise LocationChanged("Tag 观测显示夹具位置偏移，重新定位")
            visible.add(identifier)
        # At grazing angles or close range the fitted CAD predicts clipping or
        # the rear of a marker. Continuing is limited to this fixed entry path.
        # Unexpected loss of even one otherwise readable Tag remains an error.
        if any(readable and identifier not in visible for identifier, (_, readable) in expected.items()):
            raise LocationChanged("AprilTag 提前丢失，需要重新定位")

    def interrupt(self):
        try:
            if time.monotonic() >= self.deadline: raise ValueError("夹持入槽超时")
            frame = self.owner.vision.tags
            if not self.owner.vision.current(frame, age=.3): raise ValueError("相机反馈中断，已停止入槽")
            stamp = self.owner.vision.stamp(frame.header)
            if stamp != self.last_stamp:
                self.last_stamp = stamp
                self.check(frame)
        except ValueError as error:
            self.error = error
            return True
        return False

    async def run(self):
        if self.task.tag_turns is None: raise ValueError("请先通过双 Tag 确认夹具位置")
        # Verify visible Tag 0 immediately before freezing the entry reference.
        try:
            await self.task.view.sample((0,))
        except TagsMissing as error:
            raise LocationChanged("入槽前需要重新定位 AprilTag 0") from error
        await self.verify_view()
        above = grip_pose(self.board, LIFT)
        front = above.copy()
        front[:3, 3] -= self.board[:3, 1]*.04
        target = grip_pose(self.board)
        start = tcp(self.owner.snapshot_model, self.task.motion.q())[0]
        path = (start, front, above, target)
        travel = sum(np.linalg.norm(b[:3, 3]-a[:3, 3]) for a, b in zip(path, path[1:]))
        if travel > .25: raise ValueError("夹持入槽路径超过 250 mm，已保持")
        self.task.set_stage("inserting", "水平接近并进入夹持槽")
        # One collision-checked action, sampled at 3 mm by MoveIt. Camera checks
        # run during execution; do not stop/restart the motors every 5 mm.
        reached = await self.task.motion.move(target, cartesian=True, via=(front, above), interrupt=self.interrupt)
        if not reached or self.error:
            raise self.error or ValueError("入槽动作中断，尚未到达夹持位置")
        actual = tcp(self.owner.snapshot_model, self.task.motion.q())[0]
        angle = np.linalg.norm(cv2.Rodrigues(target[:3, :3]@actual[:3, :3].T)[0])
        if np.linalg.norm(actual[:3, 3]-target[:3, 3]) > .001 or angle > math.radians(.8):
            raise ValueError("夹爪尚未到达夹持位置，不能闭爪")
        if self.owner.joints.get("finger_left", 0) < .02825:
            raise ValueError("入槽过程中夹爪未保持完全张开")
        # Two advancing frames are required even when neither marker is visible.
        await self.verify_view()
        await self.verify_view()
        return self.board.copy()
