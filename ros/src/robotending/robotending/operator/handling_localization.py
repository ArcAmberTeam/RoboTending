"""Locate a stationary PickDock from decoded corners and measured camera baselines."""
import itertools
import math
import time
from dataclasses import dataclass
from datetime import datetime, timezone

import numpy as np

from .handling_geometry import TAG_CORNERS, TIP_CAD, tag_mount, tcp
from .handling_motion import CartesianPathUnavailable
from .handling_view import TagsMissing, ViewNotCentered, frame_view


# The CAD fingertip has 6 mm of floor clearance. Reserve half for pose uncertainty.
POSE_BUDGET_M = .003
CONTACT_POINTS = np.array([TIP_CAD, TIP_CAD + [.02, 0, 0], TIP_CAD - [.02, 0, 0], [0., 0., 0.]])


class MoreViews(ValueError):
    """The available rays do not yet resolve the physical grasp."""


@dataclass
class Sight:
    origin: np.ndarray
    rays: np.ndarray


async def capture(task, ids):
    owner = task.owner
    samples = []
    previous = None
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        await task.pause(.06)
        frame = owner.vision.tags
        if not owner.vision.current(frame, age=.25):
            continue
        try:
            view = frame_view(frame, ids)
        except TagsMissing:
            samples.clear()
            continue
        if view.stamp == previous:
            continue
        previous = view.stamp
        now = time.monotonic()
        history = [(t, q) for t, q in owner.joint_history if now-.4 <= t <= now]
        if (len(history) < 3 or history[-1][0]-history[0][0] < .15
                or np.max(np.ptp([q for _, q in history], axis=0)) > math.radians(.15)):
            samples.clear()
            continue
        stamp = owner.recent_stamp(frame.header.stamp)
        at, joints = min(history, key=lambda s: abs(s[0]-stamp))
        if abs(at-stamp) > .08:
            samples.clear()
            continue
        origin, optical, _, _ = owner.snapshot_model.camera(joints)
        directions = np.column_stack(((view.points-[320.,240.])/owner.focal, np.ones(len(view.points)))) @ optical.T
        directions /= np.linalg.norm(directions, axis=1)[:, None]
        samples.append(Sight(origin.copy(), directions))
        if len(samples) == 4:
            rays = np.median([sample.rays for sample in samples], axis=0)
            return Sight(np.mean([sample.origin for sample in samples], axis=0),
                         rays / np.linalg.norm(rays, axis=1)[:, None])
    raise TagsMissing("当前视角未持续看清目标 Tag 或关节反馈尚未停稳")


def _triangulate(sights):
    origins = np.array([s.origin for s in sights])
    rays = np.array([s.rays for s in sights])
    planes = np.eye(3) - rays[..., :, None] * rays[..., None, :]
    normal = planes.sum(axis=0)
    if np.any(np.linalg.eigvalsh(normal)[:, 0] < 1e-5):
        raise MoreViews("观察方向尚无足够视差")
    rhs = np.einsum("vnij,vj->ni", planes, origins)
    corners = np.linalg.solve(normal, rhs[..., None])[..., 0]
    depths = np.einsum("vni,vni->vn", corners[None, :, :]-origins[:, None, :], rays)
    if not np.all(np.isfinite(corners)) or np.any(depths < .06) or np.any(depths > .85):
        raise MoreViews("Tag 交点尚未落入相机工作距离")
    return corners


def _fit(objects, corners):
    a, b = objects.mean(axis=0), corners.mean(axis=0)
    u, _, vt = np.linalg.svd((objects-a).T @ (corners-b))
    vt[-1] *= np.linalg.det(vt.T @ u.T)
    pose = np.eye(4)
    pose[:3,:3] = vt.T @ u.T
    pose[:3,3] = b - pose[:3,:3] @ a
    return pose


def _world(pose, points):
    return points @ pose[:3,:3].T + pose[:3,3]


def solve(sights, ids, known_turns):
    """Cross-check the fitted contacts with each camera view left out in turn."""
    if len(sights) < 3:
        raise MoreViews("等待三个独立视角")
    corners = _triangulate(sights)
    choices = itertools.product(range(4), repeat=len(ids)) if known_turns is None else [
        tuple(known_turns[i] for i in ids)]
    candidates = []
    for choice in choices:
        mounts = [tag_mount(i, turn) for i, turn in zip(ids, choice)]
        objects = np.concatenate([_world(m, TAG_CORNERS) for m in mounts])
        pose = _fit(objects, corners)
        mismatch = np.linalg.norm(_world(pose, objects)-corners, axis=1)
        candidates.append((float(np.mean(mismatch**2)), pose, objects, choice))
    candidates.sort(key=lambda item:item[0])
    score, _, objects, choice = candidates[0]
    if len(candidates) > 1 and math.sqrt(candidates[1][0])-math.sqrt(score) < POSE_BUDGET_M:
        raise MoreViews("多个标记安装方向仍可解释当前观测")
    # ID 0 is on the removable cassette; ID 2 is on a different physical
    # body. Use their CAD relationship only to resolve the printed rotations.
    def bodies(xyz):
        return [_fit(objects[k:k+4], xyz[k:k+4]) for k in range(0,len(xyz),4)]

    poses = bodies(corners)
    for i, pose, turn in zip(ids, poses, choice):
        face = pose @ tag_mount(i, turn)
        if not all(face[:3,2] @ (view.origin-face[:3,3]) > 0 for view in sights):
            raise MoreViews("尚未确认标记可见面")
        if not -.1 <= pose[2,3] <= .5:
            raise MoreViews("交点尚未落入工位高度范围")
    if len(poses) == 2:
        cassette = poses[1][:3,:3].T @ (poses[0][:3,3]-poses[1][:3,3])
        if np.max(np.abs(cassette[:2])) > .062:
            raise MoreViews("所见夹具中心不在这个 PickDock 底座上")
    contacts = np.concatenate([_world(p,CONTACT_POINTS) for p in poses])
    uncertainty = 0.
    for i in range(len(sights)):
        independent = bodies(_triangulate(sights[:i]+sights[i+1:]))
        predicted = np.concatenate([_world(p,CONTACT_POINTS) for p in independent])
        uncertainty = max(uncertainty, float(np.linalg.norm(predicted-contacts, axis=1).max()))
    if uncertainty > POSE_BUDGET_M:
        raise MoreViews("不同视角预测的夹持点尚未收敛")
    return poses[0], poses[-1], dict(zip(ids, choice)), uncertainty


async def localize(task, *, pair=True):
    ids = (0, 2) if pair else (2,)
    turns = None if pair else task.tag_turns
    if not pair and turns is None:
        raise ValueError("尚未确认目标底座的 Tag 安装方向")
    model = task.owner.snapshot_model
    initial = tcp(model, task.motion.q())[0]
    optical = model.camera(task.motion.q())[1]
    lateral = optical[:2,0].copy()
    if np.linalg.norm(lateral) < .2:
        lateral = optical[:2,1].copy()
    lateral /= np.linalg.norm(lateral)
    sights = []
    reason = "等待独立视角"
    # All viewpoints are relative to the same initial pose. Never accumulate
    # retreats or travel toward an unverified grasp when a fit is uncertain.
    for side, up in ((0,0), (.018,.008), (-.018,.008), (0,.030),
                     (.030,.018), (-.030,.018), (.012,.040), (-.012,.040)):
        task.set_stage("localizing", f"多视角定位（{len(sights)+1}）")
        try:
            if side or up:
                target = initial.copy()
                target[:2,3] += side*lateral
                target[2,3] += up
                await task.motion.move(target, cartesian=True)
            await task.view.center(ids)
            sight = await capture(task, ids)
            if not sights:
                # Keep subsequent views aimed along the successful observation.
                # All offsets stay relative to one anchor even after later retries.
                centered = tcp(model, task.motion.q())[0]
                initial[:3,:3] = centered[:3,:3]
            if any(np.linalg.norm(sight.origin-s.origin) < .010 for s in sights):
                continue
            sights.append(sight)
            # A moving object can invalidate earlier views. Rebuild consensus
            # from recent observations without mixing them into a stale fix.
            recent = sights[-4:]
            pose, dock, selected, uncertainty = solve(recent, ids, turns)
        except (MoreViews, TagsMissing, ViewNotCentered, CartesianPathUnavailable) as error:
            reason = str(error)
            continue
        if pair:
            task.tag_turns = selected
        task.observation = dict(frame="base_link", boardTransform=pose.tolist(), dockTransform=dock.tolist(), tagIds=list(ids),
            measuredTiltDeg=math.degrees(math.acos(float(np.clip(dock[2,2], -1, 1)))),
            viewCount=len(recent), contactSpreadMm=1000*uncertainty,
            observedAt=datetime.now(timezone.utc).isoformat())
        return pose
    raise ValueError(f"已从可用视角复测，仍无法确定夹持位置：{reason}")
