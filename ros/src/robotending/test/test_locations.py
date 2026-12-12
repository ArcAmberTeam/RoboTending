"""AprilTag preview/confirm boundary, with inert geometry and a replaceable store."""
from copy import deepcopy
import math
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from geometry_msgs.msg import Point32
from rebotarm_apriltag_msgs.msg import AprilTagDetection, AprilTagFrame
from robotending.operator.locations import Locations
from robotending.operator.motion import ARM
from robotending_core.vision.camera_calibration import tag_object_points
from robotending_core.vision.visual_servo import ServoConfig


class MemoryStore:
    def __init__(self): self.records = {}
    def load(self): return deepcopy(self.records)
    def save(self, location, record):
        self.records[location] = deepcopy(record)
        return self.load()


def result(future):
    deadline = time.monotonic() + 2
    while not future.done() and time.monotonic() < deadline: time.sleep(.005)
    assert future.done()
    return future.result()


def owner():
    now = time.monotonic()
    points, _ = cv2.projectPoints(tag_object_points(ServoConfig(tag_size_mm=40.)),
        np.array([.2, .1, 0.]), np.array([.01, .02, .4]),
        np.array([[462., 0, 320], [0, 462., 240], [0, 0, 1.]]), np.zeros(5))
    tag = AprilTagDetection(id=2, size_px=46., corners=[Point32(x=float(x), y=float(y)) for x, y in points.reshape(-1, 2)])
    tag.center = Point32(x=float(points[:, 0, 0].mean()), y=float(points[:, 0, 1].mean()))
    frame = AprilTagFrame(family="25h9", frame_valid=True, image_width=640, image_height=480, detections=[tag])
    basis = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    vision = SimpleNamespace(selected="camera", source="gripper_camera_optical_frame", tags=frame,
        configuration=SimpleNamespace(resolution=SimpleNamespace(id="480p", width=640, height=480)),
        current=lambda message, age=.25: True)
    return SimpleNamespace(vision=vision, size=40., focal=462., mode="read_only", joints_at=now,
        joints=dict.fromkeys(ARM, 0.), recent_stamp=lambda stamp: now - .02, availability=lambda stamp: ({}, False),
        joint_history=[(now - age, np.zeros(6)) for age in (.4, .3, .2, .1, 0)],
        snapshot_model=SimpleNamespace(basis=basis, offset=np.zeros(3),
            camera=lambda joints: (np.array([.1, .2, .3]), basis, None, None)))


def request(location="fixture"):
    return dict(location=location, tagId=2, family="25h9", size=40., camera="camera", resolution="480p")


def test_tag_preview_requires_confirmation_and_persists_adjusted_base_frame():
    store, node = MemoryStore(), owner()
    service = Locations(store)
    try:
        draft = service.capture(node, request())
        assert store.records == {}
        assert draft["point"] == pytest.approx({"x": 10., "y": 400.}, abs=.01)
        saved = result(service.save(node, dict(location="fixture", draft=draft["draft"], xMm=50., yMm=300.)))
        assert saved["configured"] is False
        np.testing.assert_allclose(np.array(saved["locations"]["fixture"]["transform"])[:3, 3], [.4, .15, .28], atol=1e-5)
        assert saved["locations"]["fixture"]["motionReady"] is False
        second = service.capture(node, request("output_tray"))
        saved = result(service.save(node, dict(location="output_tray", draft=second["draft"], xMm=-40., yMm=250.)))
        assert saved["configured"] is True and "input_tray" not in saved["locations"]
        restarted = Locations(store)
        try:
            assert result(restarted.state(node))["configured"] is True
        finally: restarted.close()
    finally: service.close()


def test_enabled_stationary_arm_can_confirm_fixture_without_changing_control_mode():
    store, node = MemoryStore(), owner()
    node.mode = "rviz"
    service = Locations(store)
    try:
        draft = service.capture(node, request())
        assert store.records == {} and node.mode == "rviz"
        saved = result(service.save(node, dict(location="fixture", draft=draft["draft"], xMm=10., yMm=400.)))
        assert saved["locations"]["fixture"]["confirmed"] is True
        assert node.mode == "rviz"
    finally: service.close()


def test_manual_search_point_saves_without_camera_or_tags_and_survives_restart():
    store, node = MemoryStore(), owner()
    node.mode = "rviz"
    node.vision.selected = ""
    node.vision.configuration = node.vision.tags = None
    node.vision.current = lambda *a, **k: False
    service = Locations(store)
    try:
        draft = service.begin(node, {"location": "fixture"})
        assert store.records == {}
        saved = result(service.save(node, dict(location="fixture", draft=draft["draft"], xMm=100., yMm=300.)))
        record = saved["locations"]["fixture"]
        assert record["source"] == "manual-search" and record["confirmed"]
        assert "transform" not in record and "tagId" not in record
        np.testing.assert_allclose(record["searchPoint"], [.4, .1, .3])
        assert record["point"] == pytest.approx({"x":100.,"y":300.})
        restarted = Locations(store)
        try: assert result(restarted.state(node))["locations"]["fixture"]["source"] == "manual-search"
        finally: restarted.close()
        assert node.mode == "rviz"
    finally: service.close()


def test_manual_search_begin_rejects_motion_and_stale_feedback():
    node = owner()
    service = Locations(MemoryStore())
    try:
        node.joint_history[-1][1][0] = .1
        with pytest.raises(ValueError): service.begin(node, {"location":"fixture"})
        node.joint_history[-1][1][0] = 0
        node.joints_at -= 1
        with pytest.raises(ValueError): service.begin(node, {"location":"fixture"})
        assert service.drafts == {}
    finally: service.close()


def test_radar_uses_latest_visual_fix_in_live_and_offline_frames():
    store, node = MemoryStore(), owner()
    service = Locations(store)
    try:
        draft = service.begin(node, {"location": "fixture"})
        result(service.save(node, dict(location="fixture", draft=draft["draft"], xMm=100., yMm=300.)))
        board = np.eye(4)
        board[:3, 3] = [.35, .14, .05]
        store.records["fixture"]["visualFix"] = dict(frame="base_link", boardTransform=board.tolist())
        for age in (0., 2.):
            node.joints_at = time.monotonic() - age
            record = result(service.state(node))["locations"]["fixture"]
            assert record["point"] == pytest.approx({"x":60., "y":250.})
            np.testing.assert_allclose(record["searchPoint"], [.4,.1,.3])
    finally: service.close()


@pytest.mark.parametrize("problem", ["stale", "moving", "enabled_moving", "tracking", "mismatch", "resolution", "tag", "duplicate", "busy"])
def test_rejects_unusable_tag_samples_without_writing(problem):
    store, node = MemoryStore(), owner()
    service = Locations(store)
    if problem == "stale": node.vision.current = lambda *args, **kwargs: False
    if problem == "moving": node.joint_history[-1][1][0] = .1
    if problem == "enabled_moving":
        node.mode = "rviz"
        node.joint_history[-1][1][0] = .1
    if problem == "tracking": node.mode = "tag"
    if problem == "mismatch": node.recent_stamp = lambda stamp: time.monotonic() - .55
    if problem == "resolution": node.vision.configuration.resolution.width = 1280
    if problem == "tag": node.vision.tags.detections = []
    if problem == "duplicate": node.vision.tags.detections = list(node.vision.tags.detections) * 2
    if problem == "busy": node.availability = lambda stamp: ({}, True)
    try:
        with pytest.raises(ValueError): service.capture(node, request())
        assert store.records == {}
    finally: service.close()


def test_save_rejects_missing_draft_changed_camera_and_bad_coordinates():
    store, node = MemoryStore(), owner()
    service = Locations(store)
    try:
        draft = service.capture(node, request())
        values = dict(location="fixture", draft=draft["draft"], xMm=10., yMm=200.)
        with pytest.raises(ValueError): service.save(node, {**values, "draft": "not-a-draft"})
        for bad in (math.nan, math.inf, 501., True, "20"):
            with pytest.raises(ValueError): service.save(node, {**values, "xMm": bad})
        node.vision.selected = "changed"
        with pytest.raises(ValueError): service.save(node, values)
        assert store.records == {}
    finally: service.close()
