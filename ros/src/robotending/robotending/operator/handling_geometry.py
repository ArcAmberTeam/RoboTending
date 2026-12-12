"""PickDock geometry in metres, derived from the user's FreeCAD assembly."""

import math
from dataclasses import dataclass

import cv2
import numpy as np

from robotending_core.arm.robot_model import compose_transform
from robotending_core.approach.whole_arm_approach import solve_bounded


TAG_SIDE = .04
TAG_CORNERS = np.array([[-.02, .02, 0], [.02, .02, 0], [.02, -.02, 0], [-.02, -.02, 0]])
TAG_CAD = {
    0: compose_transform((-.011, -.0494, .0415), (math.pi/2, 0, 0)),
    2: compose_transform((0, -.098, .004)),
}
TIP_CAD = np.array([0., 0., .080])  # 6 mm above the CAD pocket floor.
LIFT = .060  # Clears the 14 mm locating peg before any horizontal travel.
RETRACT = .060
GRASP_WIDTH = .040


def tcp(model, joints):
    camera, optical, axes, origins = model.camera(joints)
    rotation = optical @ model.basis.T
    pose = compose_transform()
    pose[:3, :3] = rotation
    pose[:3, 3] = camera - rotation @ model.offset
    return pose, axes, origins


def require_pose(value):
    pose = np.asarray(value, dtype=float)
    if (pose.shape != (4, 4) or not np.all(np.isfinite(pose))
            or not np.allclose(pose[3], [0, 0, 0, 1])
            or not np.allclose(pose[:3, :3].T@pose[:3, :3], np.eye(3), atol=1e-5)
            or not math.isclose(np.linalg.det(pose[:3, :3]), 1., abs_tol=1e-5)):
        raise ValueError("夹具位姿无效")
    return pose


def board_from_record(record):
    if (record.get("frame") != "base_link" or record.get("family") != "25h9"
            or record.get("tagId") not in TAG_CAD or abs(record.get("tagSizeMm", 0)-40) > .01):
        raise ValueError("该工位需要使用 40 mm 的 25h9 Tag 0 或 2 标定")
    board = require_pose(record["transform"]) @ np.linalg.inv(TAG_CAD[record["tagId"]])
    return board


@dataclass(frozen=True)
class SearchReference:
    position: np.ndarray
    board: np.ndarray | None = None

    def confirm(self, observed):
        if not -.1 <= observed[2, 3] <= .5:
            raise ValueError("识别到的底座高度超出工位范围")


def search_from_record(record):
    if record.get("source") != "manual-search":
        board = board_from_record(record)
        hint = SearchReference(board[:3, 3].copy(), board)
    else:
        position = np.asarray(record.get("searchPoint"), dtype=float)
        if (record.get("frame") != "base_link" or not record.get("confirmed")
                or position.shape != (3,) or not np.all(np.isfinite(position))):
            raise ValueError("搜索标点无效，请重新标定")
        hint = SearchReference(position)
    fix = record.get("visualFix")
    if not fix:
        return hint
    if fix.get("frame") != "base_link":
        raise ValueError("视觉标点坐标系无效")
    measured = require_pose(fix["boardTransform"])
    hint.confirm(measured)
    return SearchReference(measured[:3, 3].copy(), measured if hint.board is not None else None)


def downward_view(model, start, degrees, limits):
    """Pitch the optical axis down while preserving the raised TCP position."""
    pose = tcp(model, start)[0]
    initial = model.camera(start)[1][2, 2]
    candidates = []
    for sign in (-1, 1):
        q = np.array(start).copy()
        q[3] += sign*math.radians(degrees)
        if limits[3][0] <= q[3] <= limits[3][1]:
            optical_z = model.camera(q)[1][2, 2]
            if optical_z < initial-.01:
                target = tcp(model, q)[0]
                target[:3, 3] = pose[:3, 3]
                candidates.append((optical_z, target))
    if not candidates: raise ValueError("已达到低头搜索角度范围")
    return min(candidates, key=lambda item: item[0])[1]


def tag_mount(identifier, quarter_turns=0):
    return TAG_CAD[identifier]@compose_transform(rpy=(0., 0., quarter_turns*math.pi/2))


def look_pose(board, model, elevation=.18, distance=.10, inverted=False):
    """Oblique view of the vertical ID 0 and the horizontal ID 2 shelf."""
    target = board[:3, :3]@np.array([-.005, -.06, .035]) + board[:3, 3]
    camera = target + board[:3, :3]@np.array([0., -distance, elevation])
    forward = target-camera; forward /= np.linalg.norm(forward)
    right = np.cross(forward, board[:3, 2]); right /= np.linalg.norm(right)
    optical = np.column_stack([right, np.cross(forward, right), forward])
    if inverted: optical[:, :2] *= -1
    rotation = optical@model.basis.T
    pose = compose_transform()
    pose[:3, :3], pose[:3, 3] = rotation, camera-rotation@model.offset
    return pose


def grip_pose(board, height=0.):
    # TCP +X is forward towards the finger tips, +Y is the opening axis.
    pose = compose_transform()
    pose[:3, :3] = board[:3, :3]@np.array([[0, 1, 0], [0, 0, -1], [-1, 0, 0.]])
    pose[:3, 3] = board[:3, :3]@(TIP_CAD+[0, 0, height])+board[:3, 3]
    return pose


def inverse(model, start, target, limits):
    lower, upper = np.asarray(limits).T
    seeds = [np.asarray(start)]
    bearing = math.atan2(target[1, 3], target[0, 3])
    for values in ((-70, -70, 45, 0, 0), (-120, -100, 60, 0, 0),
                   (-80, -70, 30, 0, 90), (-80, -70, 30, 0, -90),
                   (-150, -140, -60, 0, 0)):
        seeds.append(np.r_[bearing, np.radians(values)])
    solutions = []
    for seed in seeds:
        q = np.clip(seed, lower, upper)
        for _ in range(200):
            pose, axes, origins = tcp(model, q)
            offset = target[:3, 3]-pose[:3, 3]
            rotation = cv2.Rodrigues(target[:3, :3]@pose[:3, :3].T)[0].reshape(3)
            if np.linalg.norm(offset) < .001 and np.linalg.norm(rotation) < math.radians(.8):
                solutions.append(q.copy()); break
            jacobian = np.vstack([np.cross(axes, pose[:3, 3]-origins).T, axes.T*.15])
            delta = solve_bounded(jacobian*5, np.r_[offset, rotation*.15]*5,
                                  np.maximum(lower-q, -.10), np.minimum(upper-q, .10))
            if np.max(np.abs(delta)) < 1e-6: break
            q = np.clip(q+delta, lower, upper)
    if not solutions: raise ValueError("当前限位内无法到达此取放姿态，已保持")
    return min(solutions, key=lambda q: np.linalg.norm(q-start))
