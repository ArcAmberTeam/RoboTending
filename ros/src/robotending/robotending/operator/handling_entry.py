"""Measured PickDock entry with bounded, predicted near-field occlusion.

The top-access pockets cannot be entered through their front wall. Approach
above that wall, translate over the pockets, then insert. Loss of a marker is
never the closing trigger; the measured tool endpoint remains authoritative.
"""

import math
import time

import cv2
import numpy as np

from .handling_geometry import LIFT, MAX_REPROJECTION_ERROR_PX, grip_pose, tag_mount, tcp


def projections(model, joints, board, turns, focal):
    camera, optical, _, _ = model.camera(joints)
    corners = np.array([[-.02, .02, 0], [.02, .02, 0], [.02, -.02, 0], [-.02, -.02, 0]])
    result = {}
    for identifier in (0, 2):
        tag = board@tag_mount(identifier, turns[identifier])
        world = corners@tag[:3, :3].T+tag[:3, 3]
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
        self.last_stamp = None
        self.deadline = time.monotonic()+100
        self.error = ""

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
        expected = projections(self.owner.snapshot_model, joints, self.board,
                               self.task.tag_turns, self.owner.focal)
        visible = set()
        for identifier, (pixels, _) in expected.items():
            tags = [tag for tag in frame.detections if tag.id == identifier]
            if not tags: continue
            if len(tags) != 1 or pixels is None:
                raise ValueError("AprilTag 与已锁定的夹持位置不一致")
            measured = np.array([(p.x, p.y) for p in tags[0].corners])
            if (measured.shape != (4, 2) or not np.all(np.isfinite(measured))
                    or np.sqrt(np.mean(np.sum((measured-pixels)**2, axis=1))) > 2*MAX_REPROJECTION_ERROR_PX):
                raise ValueError("夹具位置或相机标定发生偏差，已停止入槽")
            visible.add(identifier)
        # At grazing angles or close range the fitted CAD predicts clipping or
        # the rear of a marker. Continuing is limited to this fixed entry path.
        # Unexpected loss of even one otherwise readable Tag remains an error.
        if any(readable and identifier not in visible for identifier, (_, readable) in expected.items()):
            raise ValueError("AprilTag 提前丢失，尚未进入预期遮挡位置，已停止入槽")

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
            self.error = str(error)
            return True
        return False

    async def run(self):
        if self.task.tag_turns is None: raise ValueError("请先通过双 Tag 确认夹具位置")
        # Verify visible Tag 0 immediately before freezing the entry reference.
        await self.task.view.sample((0,))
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
            raise ValueError(self.error or "入槽动作中断，尚未到达夹持位置")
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
