"""Save manual search points or observed Tag references without moving the arm."""

from datetime import datetime, timezone
import math
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from rclpy.task import Future
from robotending_core.vision.target_tag import TargetTag
from robotending_core.vision.tag_families import TAG_FAMILY_MAX_IDS
from .motion import tag_observation
from .location_store import LocationStore


LOCATIONS = {"fixture", "output_tray", "input_tray"}


class Locations:
    def __init__(self, store=None):
        self.store = store if store is not None else LocationStore()
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="location-db")
        self.drafts = {}

    def database(self, operation, finish):
        result = Future()
        def complete(call):
            try: result.set_result(finish(call.result()))
            except Exception as error: result.set_exception(ValueError(f"本地 MySQL 读写失败：{error}"))
        self.worker.submit(operation).add_done_callback(complete)
        return result

    @staticmethod
    def tcp(owner, joints):
        camera, basis, _, _ = owner.snapshot_model.camera(joints)
        rotation = basis @ owner.snapshot_model.basis.T
        transform = np.eye(4)
        transform[:3, :3] = rotation
        transform[:3, 3] = camera - rotation @ owner.snapshot_model.offset
        return transform

    @staticmethod
    def horizontal(reference):
        """Radar search points lie in a horizontal plane, including when looking down."""
        forward = reference[:2, 0].copy()
        if np.linalg.norm(forward) < .05:
            forward = np.array([reference[1, 1], -reference[0, 1]])
        forward /= np.linalg.norm(forward)
        result = np.eye(4)
        result[:3, 3] = reference[:3, 3]
        result[:2, 0] = forward
        result[:2, 1] = [-forward[1], forward[0]]
        return result

    @staticmethod
    def stationary(owner):
        now = time.monotonic()
        _, busy = owner.availability(now)
        if busy or owner.mode not in {"disabled", "read_only", "hold", "rviz"}:
            raise ValueError("请先停止当前任务并保持机械臂静止")
        history = [(stamp, q) for stamp, q in owner.joint_history if now-.45 <= stamp <= now]
        if (now-owner.joints_at > .25 or len(history) < 3 or history[-1][0]-history[0][0] < .15
                or np.max(np.ptp([q for _, q in history], axis=0)) > math.radians(.15)):
            raise ValueError("请等待机械臂静止且关节反馈稳定后再标定")
        return history

    def begin(self, owner, request):
        location = request.get("location")
        if location not in LOCATIONS: raise ValueError("无效的标定位置")
        history = self.stationary(owner)
        reference = self.horizontal(self.tcp(owner, history[-1][1]))
        record = {"source": "manual-search", "frame": "base_link", "motionReady": False}
        token = str(uuid.uuid4())
        self.drafts[location] = (token, time.monotonic(), record, reference, 0.)
        return {"draft": token, "location": location, "point": {"x": 0., "y": 250.}}

    @staticmethod
    def presented(records, reference):
        result = {}
        for key, record in records.items():
            item = dict(record)
            fix = record.get("visualFix")
            current = reference
            if fix and current is None and "reference" in record:
                current = np.array(record["reference"])
            if current is not None:
                manual = record.get("source") == "manual-search"
                basis = Locations.horizontal(current) if manual or fix else current
                if fix:
                    position = np.array(fix["boardTransform"])[:3, 3]
                elif manual:
                    position = np.array(record["searchPoint"])
                else:
                    position = np.array(record["transform"])[:3, 3]
                point = basis[:3, :3].T @ (position - basis[:3, 3])
                item["point"] = {"x": float(-point[1] * 1000), "y": float(point[0] * 1000)}
            result[key] = item
        return result

    def state(self, owner):
        vision = owner.vision
        tags = vision.tags if vision.current(vision.tags, age=.25) else None
        reference = None
        if time.monotonic() - owner.joints_at <= .25:
            from .motion import ARM
            reference = self.tcp(owner, [owner.joints[name] for name in ARM])
        snapshot = {"camera": vision.selected,
                "resolution": vision.configuration.resolution.id if vision.configuration else "",
                "tagSizeMm": owner.size,
                "tags": [{"id": tag.id, "family": tags.family} for tag in tags.detections]
                        if tags is not None and tags.frame_valid else []}
        return self.database(self.store.load, lambda records: {**snapshot,
            "locations": self.presented(records, reference),
            "configured": all(key in records for key in ("fixture", "output_tray"))})

    def capture(self, owner, request):
        location, tag_id, family, size = (request.get(key) for key in ("location", "tagId", "family", "size"))
        if location not in LOCATIONS: raise ValueError("无效的标定位置")
        if (family not in TAG_FAMILY_MAX_IDS or type(tag_id) is not int
                or not 0 <= tag_id <= TAG_FAMILY_MAX_IDS[family]):
            raise ValueError("请选择有效 AprilTag")
        if type(size) not in (int, float) or not math.isfinite(size) or not 10 <= size <= 300:
            raise ValueError("Tag 边长必须为 10–300 mm")
        vision = owner.vision
        config, frame = vision.configuration, vision.tags
        if (config is None or request.get("camera") != vision.selected
                or request.get("resolution") != config.resolution.id):
            raise ValueError("摄像头或分辨率已改变，请重新打开标定")
        if (vision.source != "gripper_camera_optical_frame"
                or (config.resolution.width, config.resolution.height) != (640, 480)):
            raise ValueError("当前相机模式没有对应内参和安装外参，请选择夹爪相机 480p")
        if not vision.current(frame, age=.25): raise ValueError("未收到实时 AprilTag，请将目标放入画面")
        history = self.stationary(owner)
        observed_at = owner.recent_stamp(frame.header.stamp)
        stamp, joints = min(history, key=lambda item: abs(item[0] - observed_at))
        if abs(stamp - observed_at) > .08: raise ValueError("图像与关节反馈时间不一致，请重试")
        rotation, position, _ = tag_observation(frame, TargetTag(family, tag_id), stamp, size, owner.focal)
        camera, basis, _, _ = owner.snapshot_model.camera(joints)
        transform = np.eye(4)
        transform[:3, :3] = basis @ rotation
        transform[:3, 3] = camera + basis @ position
        if not np.all(np.isfinite(transform)): raise ValueError("Tag 参考位置解算失败")
        record = {"family": family, "tagId": tag_id, "tagSizeMm": size,
                  "frame": "base_link", "transform": transform.tolist(),
                  "camera": vision.selected, "resolution": config.resolution.id,
                  "source": "station-estimate", "motionReady": False,
                  "updatedAt": datetime.now(timezone.utc).isoformat()}
        reference = self.tcp(owner, joints)
        point = reference[:3, :3].T @ (transform[:3, 3] - reference[:3, 3])
        token = str(uuid.uuid4())
        self.drafts[location] = (token, time.monotonic(), record, reference, float(point[2]))
        return {"draft": token, "location": location, "tagId": tag_id, "family": family,
                "point": {"x": float(-point[1] * 1000), "y": float(point[0] * 1000)}}

    def save(self, owner, request):
        location, token = request.get("location"), request.get("draft")
        draft = self.drafts.get(location)
        if draft is None or draft[0] != token or time.monotonic() - draft[1] > 300:
            raise ValueError("标定草稿已过期，请重新打开标定")
        _, _, original, reference, z = draft
        manual = original.get("source") == "manual-search"
        if not manual:
            config = owner.vision.configuration
            if config is None or owner.vision.selected != original["camera"] or config.resolution.id != original["resolution"]:
                raise ValueError("相机已切换，请重新识别 AprilTag")
        x, y = request.get("xMm"), request.get("yMm")
        if any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 500 for v in (x, y)):
            raise ValueError("X、Y 坐标必须在 ±500 mm 内")
        position = reference[:3, 3] + reference[:3, :3] @ np.array([y / 1000, -x / 1000, z])
        if manual:
            geometry = {"searchPoint": position.tolist()}
        else:
            transform = np.array(original["transform"])
            transform[:3, 3] = position
            geometry = {"transform": transform.tolist()}
        record = {**original, **geometry, "confirmed": True,
                  "reference": reference.tolist(), "point": {"x": x, "y": y},
                  "updatedAt": datetime.now(timezone.utc).isoformat()}
        return self.database(lambda: self.store.save(location, record), lambda records: {
            "locations": self.presented(records, reference),
            "configured": all(key in records for key in ("fixture", "output_tray"))})

    def close(self):
        self.worker.shutdown(wait=False, cancel_futures=True)
