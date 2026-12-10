"""Bounded image centering and reversible, collision-checked pre-grasp steps."""

from dataclasses import dataclass
import math
import time

import cv2
import numpy as np

from .handling_geometry import inverse, tcp


class TagsMissing(ValueError):
    """No complete decoded observation; distinct from an invalid grasp pose."""


@dataclass(frozen=True)
class TagView:
    points: np.ndarray
    width: int
    height: int
    stamp: int

    @property
    def center(self):
        return (self.points.min(axis=0)+self.points.max(axis=0))/2

    @property
    def error(self):
        return self.center-np.array([self.width, self.height])/2

    @property
    def margin(self):
        low = self.points.min(axis=0)/[self.width, self.height]
        high = 1-self.points.max(axis=0)/[self.width, self.height]
        return float(min(*low, *high))

    @property
    def centered(self):
        return self.margin >= .12 and bool(np.all(np.abs(self.error) <= np.array([self.width, self.height])*.05))


def frame_view(frame, required=(0, 2)):
    if (frame is None or not frame.frame_valid or frame.family != "25h9"
            or (frame.image_width, frame.image_height) != (640, 480)):
        raise TagsMissing("等待夹爪相机 480p 的 AprilTag 画面")
    points = []
    for identifier in required:
        matches = [tag for tag in frame.detections if tag.id == identifier]
        if len(matches) != 1:
            raise TagsMissing(f"未完整看到 AprilTag {identifier}")
        quad = np.asarray([(p.x, p.y) for p in matches[0].corners], dtype=float)
        if (quad.shape != (4, 2) or not np.all(np.isfinite(quad))
                or matches[0].size_px < 16 or not cv2.isContourConvex(quad.astype(np.float32))
                or np.any(quad < 1) or np.any(quad > [frame.image_width-1, frame.image_height-1])):
            raise TagsMissing(f"AprilTag {identifier} 四角不完整或太小")
        points.extend(quad)
    stamp = frame.header.stamp.sec*1_000_000_000+frame.header.stamp.nanosec
    return TagView(np.array(points), frame.image_width, frame.image_height, stamp)


def center_pose(model, joints, view, focal, *, degrees=2.):
    """Turn toward the measured image center, keeping the TCP position fixed."""
    pose = tcp(model, joints)[0]
    _, optical, _, _ = model.camera(joints)
    direction = np.r_[view.error/focal, 1.]
    direction /= np.linalg.norm(direction)
    axis = np.cross([0., 0., 1.], direction)
    length = np.linalg.norm(axis)
    if length < 1e-8: return pose
    angle = min(math.acos(float(np.clip(direction[2], -1, 1))), math.radians(degrees))
    pose[:3, :3] = optical@cv2.Rodrigues(axis/length*angle)[0]@model.basis.T
    return pose


def approach_step(current, target):
    """At most 5 mm and 2 degrees before reading a new image."""
    rotation = cv2.Rodrigues(target[:3, :3]@current[:3, :3].T)[0].reshape(3)
    distance = np.linalg.norm(target[:3, 3]-current[:3, 3])
    angle = np.linalg.norm(rotation)
    if distance <= .001 and angle <= math.radians(.8): return None
    fraction = min(1., .005/max(distance, 1e-9), math.radians(2)/max(angle, 1e-9))
    step = current.copy()
    step[:3, 3] += fraction*(target[:3, 3]-current[:3, 3])
    step[:3, :3] = cv2.Rodrigues(rotation*fraction)[0]@current[:3, :3]
    return step


class HandlingView:
    def __init__(self, task):
        self.task, self.owner = task, task.owner

    def current(self, required=(0, 2)):
        frame = self.owner.vision.tags
        if not self.owner.vision.current(frame, age=.3):
            raise TagsMissing("AprilTag 图像已过期")
        return frame_view(frame, required)

    def seen(self, required=(0, 2)):
        try: self.current(required)
        except TagsMissing: return False
        return True

    def search_interrupt(self, required=(0, 2)):
        previous, count = None, 0
        def detected():
            nonlocal previous, count
            try: view = self.current(required)
            except TagsMissing:
                count = 0
                return False
            if view.stamp != previous:
                count += 1
                previous = view.stamp
            return count >= 2
        return detected

    async def sample(self, required=(0, 2), *, timeout=2.):
        deadline, previous = time.monotonic()+timeout, None
        last_error = "等待 AprilTag 稳定画面"
        while time.monotonic() < deadline:
            await self.task.pause(.06)
            try:
                view = self.current(required)
                history = [(stamp, q) for stamp, q in self.owner.joint_history if time.monotonic()-stamp <= .3]
                if (len(history) < 3 or history[-1][0]-history[0][0] < .1
                        or np.max(np.ptp([q for _, q in history], axis=0)) > math.radians(.15)):
                    raise TagsMissing("等待机械臂停稳以确认 AprilTag")
                if previous is not None and view.stamp != previous.stamp and np.linalg.norm(view.center-previous.center) < 4:
                    return view
                previous = view
            except TagsMissing as error:
                last_error, previous = str(error), None
        raise TagsMissing(last_error)

    async def center(self, required=(0, 2)):
        task, owner = self.task, self.owner
        task.set_stage("centering", "对中 AprilTag 0 和 2" if len(required) == 2 else "对中 AprilTag 2")
        start = task.motion.q()
        anchor = tcp(owner.snapshot_model, start)[0][:3, 3].copy()
        previous_error, stalled = math.inf, 0
        for _ in range(24):
            view = await self.sample(required)
            if view.centered: return view
            error = float(np.linalg.norm(view.error))
            stalled = stalled+1 if previous_error-error < 1 else 0
            if stalled >= 3: raise ValueError("AprilTag 对中未产生预期进展，请检查相机安装与标定")
            previous_error = error
            joints = task.motion.q()
            if np.max(np.abs(joints-start)) > math.radians(40):
                raise ValueError("AprilTag 对中超出本次小步调整范围")
            target = None
            for angle in (2., 1., .5):
                candidate = center_pose(owner.snapshot_model, joints, view, owner.focal, degrees=angle)
                candidate[:3, 3] = anchor
                try:
                    solved = await task.compute(inverse, owner.snapshot_model, joints, candidate, owner.snapshot_limits)
                    if np.max(np.abs(solved-joints)) <= math.radians(8):
                        target = candidate
                        break
                except ValueError: pass
            if target is None: raise ValueError("当前位置无法小步对中双 Tag，请调整相机或夹具位置")
            await task.motion.move(target, cartesian=True)
        raise ValueError("AprilTag 未能在有限步数内对中，已保持")

    async def approach(self, target, *, required=(0, 2)):
        task, owner = self.task, self.owner
        recoveries = 0
        best_remaining = math.inf
        for _ in range(160):
            view = await self.sample(required)
            if view.margin < .12:
                await self.center(required)
                view = await self.sample(required)
            previous = tcp(owner.snapshot_model, task.motion.q())[0]
            remaining = (np.linalg.norm(target[:3, 3]-previous[:3, 3])
                + .06*np.linalg.norm(cv2.Rodrigues(target[:3, :3]@previous[:3, :3].T)[0]))
            if best_remaining-remaining >= .002:
                best_remaining, recoveries = remaining, 0
            candidate = approach_step(previous, target)
            if candidate is None: return
            reason = ""
            def edge():
                nonlocal reason
                try:
                    current = self.current(required)
                    if current.margin >= .10: return False
                    reason = "AprilTag 接近画面边缘"
                except TagsMissing as error: reason = str(error)
                return True
            task.set_stage("approaching", "保持双 Tag 视野并小步接近")
            reached = await task.motion.move(candidate, cartesian=True, interrupt=edge)
            if reached and not edge(): continue
            # Edge warnings are a corrective phase of this same run. When both
            # Tags remain visible, immediately turn back toward their center;
            # undo the last 5 mm/2 degree step only if one is already lost.
            if not owner.vision.current(owner.vision.tags, age=.5):
                raise ValueError("相机反馈中断，已停止接近")
            task.set_stage("adjusting_view", "调整 AprilTag 视野并继续接近")
            if not self.seen(required):
                await task.motion.move(previous, cartesian=True)
            recoveries += 1
            if recoveries > 6:
                raise ValueError(f"{reason}；该夹持姿态无法保留双 Tag 视野，请调整相机或标记位置")
            await self.center(required)
        raise ValueError("接近未能在有限步数内完成，已保持")
