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
MAX_REPROJECTION_ERROR_PX = 10.0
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
    if board[2, 2] < .94 or not -.1 <= board[2, 3] <= .5:
        raise ValueError("标定位姿与水平底座不一致，请重新标定夹具")
    return board


@dataclass(frozen=True)
class SearchReference:
    position: np.ndarray
    board: np.ndarray | None = None
    original_position: np.ndarray | None = None

    def confirm(self, observed):
        if not -.1 <= observed[2, 3] <= .5:
            raise ValueError("识别到的底座高度超出工位范围")
        anchor = self.position if self.original_position is None else self.original_position
        if self.board is not None:
            if np.linalg.norm(observed[:3, 3]-anchor) > .035:
                raise ValueError("实时夹具位置与保存标点相差超过 35 mm，请重新标定")
        else:
            actual = observed[:2, 3]
            hint = anchor[:2]
            angle = math.atan2(actual[1], actual[0])-math.atan2(hint[1], hint[0])
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if np.linalg.norm(actual-hint) > .25 or abs(angle) > math.radians(45):
                raise ValueError("识别到的底座不在标点附近，请调整搜索标点")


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
    # A prior fix guides reacquisition. Keep the original manual search area.
    return SearchReference(measured[:3, 3].copy(), measured if hint.board is not None else None,
                           original_position=hint.position)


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


def board_observation(frame, focal):
    if (frame is None or not frame.frame_valid or frame.family != "25h9"
            or (frame.image_width, frame.image_height) != (640, 480)):
        raise ValueError("等待夹爪相机 480p 的 Tag 0 和 2")
    image_points = []
    for tag_id in (0, 2):
        matches = [tag for tag in frame.detections if tag.id == tag_id]
        if len(matches) != 1 or matches[0].size_px < 24:
            raise ValueError("需要同时看清 Tag 0 和 Tag 2")
        tag = matches[0]
        points = np.array([(c.x, c.y) for c in tag.corners], dtype=float)
        if points.shape != (4, 2) or not np.all(np.isfinite(points)):
            raise ValueError("Tag 四角数据无效")
        if np.any(points < 3) or np.any(points > np.array([637, 477])):
            raise ValueError("Tag 靠近画面边缘")
        image_points.extend(points)
    pixels = np.array(image_points)
    intrinsic = np.array([[focal, 0, 320], [0, focal, 240], [0, 0, 1.]])
    candidates = []
    # Decoded corner order follows the printed marker, which may be rotated on
    # its square CAD pad. Fit only the 16 discrete mounting choices; never move
    # pad centers, change Tag size, or relax the physical reprojection bound.
    for turn0 in range(4):
        for turn2 in range(4):
            turns = {0: turn0, 2: turn2}
            objects = np.concatenate([TAG_CORNERS@tag_mount(i, turns[i])[:3, :3].T+TAG_CAD[i][:3, 3] for i in (0, 2)])
            try:
                success, rotation, position = cv2.solvePnP(objects, pixels, intrinsic, np.zeros(5), flags=cv2.SOLVEPNP_SQPNP)
                if not success: continue
                rotation, position = cv2.solvePnPRefineLM(objects, pixels, intrinsic, np.zeros(5), rotation, position)
                matrix = cv2.Rodrigues(rotation)[0]
                camera_points = objects@matrix.T+position.reshape(3)
                if (not np.all(np.isfinite(camera_points)) or np.min(camera_points[:, 2]) < .06
                        or np.max(camera_points[:, 2]) > .8): continue
                projected = cv2.projectPoints(objects, rotation, position, intrinsic, np.zeros(5))[0].reshape(-1, 2)
                error = float(np.sqrt(np.mean(np.sum((projected-pixels)**2, axis=1))))
                pose = compose_transform()
                pose[:3, :3], pose[:3, 3] = matrix, position.reshape(3)
                candidates.append((error, pose, turns))
            except cv2.error: continue
    candidates.sort(key=lambda item: item[0])
    if not candidates: raise ValueError("双 Tag 定位未通过正深度检查")
    error, pose, turns = candidates[0]
    if error > MAX_REPROJECTION_ERROR_PX:
        raise ValueError(f"双 Tag 与夹具 CAD 几何不匹配（重投影误差 {error:.2f} px，上限 {MAX_REPROJECTION_ERROR_PX:g} px）")
    if len(candidates) > 1 and candidates[1][0]-error < .5:
        raise ValueError("双 Tag 安装方向存在歧义，请调整观察角度")
    return pose, error, turns


class TabletopMismatch(ValueError):
    """The corner observations do not support the level PickDock model."""


def tabletop_pose(board, base_camera, frame, ids, turns, focal, *, require_level=False):
    """Refit XYZ and heading to the observed corners on the known level table."""
    tilt = math.degrees(math.acos(float(np.clip(board[2, 2], -1, 1))))
    if board[2, 2] >= .985 and not require_level:
        return board, tilt
    mounts = [tag_mount(i, turns[i]) for i in ids]
    points = np.concatenate([TAG_CORNERS @ mount[:3, :3].T + mount[:3, 3] for mount in mounts])
    tags = {tag.id: tag for tag in frame.detections}
    pixels = np.array([(p.x, p.y) for i in ids for p in tags[i].corners])
    heading = math.atan2(board[1, 0], board[0, 0])
    params = np.r_[board[:3, 3], heading]

    def project(values):
        pose = compose_transform(values[:3], (0., 0., values[3]))
        camera_points = (points @ pose[:3, :3].T + values[:3] - base_camera[:3, 3]) @ base_camera[:3, :3]
        if not np.all((camera_points[:, 2] >= .06) & (camera_points[:, 2] <= .80)):
            raise ValueError("桌面位姿复核超出相机测距范围")
        return camera_points[:, :2] / camera_points[:, 2, None] * focal + [320., 240.]

    for _ in range(12):
        projected = project(params)
        jacobian = np.column_stack([((project(params + delta) - projected) / 1e-5).ravel()
                                    for delta in np.eye(4) * 1e-5])
        step, _, rank, _ = np.linalg.lstsq(jacobian, (pixels - projected).ravel(), rcond=None)
        if rank != 4 or not np.all(np.isfinite(step)):
            raise ValueError("Tag 角点无法确定桌面位置与朝向")
        params += step
        if np.linalg.norm(step) < 1e-7:
            break
    errors = np.linalg.norm(project(params) - pixels, axis=1).reshape(len(ids), 4)
    rms = float(np.sqrt(np.mean(errors**2, axis=1)).max())
    if rms > 2. or errors.max() > 4. or not np.isfinite(rms):
        raise TabletopMismatch(f"实测底座倾角 {tilt:.1f}°，水平桌面模型与 Tag 角点不一致"
                               f"（重投影误差 {rms:.1f} px），请检查底座和相机标定")
    return compose_transform(params[:3], (0., 0., params[3])), tilt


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
