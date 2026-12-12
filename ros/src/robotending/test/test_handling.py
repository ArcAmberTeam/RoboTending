"""Hardware-free regression for CAD alignment, motion bounds and cancellation."""
import math
import time
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from geometry_msgs.msg import Point32
from rebotarm_apriltag_msgs.msg import AprilTagDetection, AprilTagFrame
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robotending.arm.gripper import GripServo
from robotending.operator.handling import Handling
from robotending.operator.handling_geometry import (TAG_CAD, board_from_record,
                                                    grip_pose, look_pose, TIP_CAD, search_from_record,
                                                    downward_view, tag_mount)
from robotending.operator.handling_motion import retime, pose_message
from robotending.operator.motion import ARM


def frame():
    # Oblique camera in front of the assembly: both perpendicular tags visible.
    model = SimpleNamespace(basis=np.eye(3), offset=np.zeros(3))
    camera = look_pose(np.eye(4), model)
    transform = np.linalg.inv(camera)
    corners = np.array([[-.02, .02, 0], [.02, .02, 0], [.02, -.02, 0], [-.02, -.02, 0]])
    intrinsic = np.array([[462., 0, 320], [0, 462., 240], [0, 0, 1.]])
    detections = []
    for identifier in TAG_CAD:
        tag = tag_mount(identifier)
        points = corners@tag[:3, :3].T+tag[:3, 3]
        pixels = cv2.projectPoints(points, cv2.Rodrigues(transform[:3, :3])[0], transform[:3, 3], intrinsic, np.zeros(5))[0]
        detections.append(AprilTagDetection(id=identifier, size_px=60.,
            corners=[Point32(x=float(x), y=float(y)) for x, y in pixels.reshape(-1, 2)]))
    return AprilTagFrame(family="25h9", frame_valid=True, image_width=640, image_height=480, detections=detections), transform


def test_dual_tags_recover_assembly_not_midpoint():
    for identifier in (0, 2):
        record = dict(frame="base_link", family="25h9", tagId=identifier, tagSizeMm=40., transform=TAG_CAD[identifier])
        np.testing.assert_allclose(board_from_record(record), np.eye(4), atol=1e-9)
    target = grip_pose(np.eye(4))
    np.testing.assert_allclose(target[:3, 3], TIP_CAD)
    np.testing.assert_allclose(target[:3, 0], [0, 0, -1])
    np.testing.assert_allclose(target[:3, 1], [1, 0, 0])
    message = pose_message(target)
    assert sum(v*v for v in (message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w)) == pytest.approx(1)



@pytest.mark.parametrize("invalid", ["missing", "wrong_family", "duplicates", "wrong_size"])
def test_rejects_bad_geometry(invalid):
    image, _ = frame()
    if invalid == "missing": image.detections.pop()
    if invalid == "wrong_family": image.family = "36h11"
    if invalid == "duplicates": image.detections.append(image.detections[0])
    if invalid == "wrong_size": image.image_width = 1280
    from robotending.operator.handling_view import frame_view
    with pytest.raises(ValueError): frame_view(image)


def test_gripper_contact_is_bounded_and_preserved_on_stop():
    position = -40/57*5
    servo = GripServo(position, -35/57*5, .2, 0.)
    contact = False
    for n in range(1, 100):
        effort, reached, contact = servo.step(position, 0., n*.05)
        assert 0 <= effort <= .2 and not reached
        if contact: break
    assert contact
    servo.hold(position)
    assert servo.step(position, 0., n*.05+.05)[0] == pytest.approx(.2)
    with pytest.raises(RuntimeError): servo.step(math.nan, 0., 10.)


def test_gripper_stop_before_contact_freezes_target():
    servo = GripServo(-5, 0., .2, 0.)
    servo.step(-5, 0., .05)
    servo.hold(-4.9)
    assert servo.step(-4.9, 0., .1)[0] == pytest.approx(0.)


def test_retime_rejects_jump_and_limits_then_enforces_physical_speed():
    model = SimpleNamespace(offset=np.zeros(3), basis=np.eye(3),
        camera=lambda q: (np.array([q[0], 0, 0]), np.eye(3), None, None))
    limits = [(-1., 1.)]*6
    trajectory = JointTrajectory(joint_names=list(ARM), points=[
        JointTrajectoryPoint(positions=[v, 0., 0., 0., 0., 0.]) for v in (0., .01, .02)])
    result, duration = retime(trajectory, np.zeros(6), limits, model, cartesian=True, speed_deg_s=4.)
    assert duration >= 4.1 and len(result.points) > 3
    trajectory.points[-1].positions[0] = .5
    with pytest.raises(ValueError): retime(trajectory, np.zeros(6), limits, model)


def inert_task(tmp_path):
    task = Handling.__new__(Handling)
    vision = SimpleNamespace(selected="ugreen", source="gripper_camera_optical_frame",
        configuration=SimpleNamespace(resolution=SimpleNamespace(id="480p")), tags=object(), current=lambda *a, **k: True)
    task.owner = SimpleNamespace(mode="hold", joints_at=time.monotonic(), joints={"finger_left": .0285},
        size=40., vision=vision, availability=lambda now: ({}, False), halt=Mock())
    task.owner.joint_history=[(time.monotonic()-age,np.zeros(6)) for age in (.3,.2,.1,0)]
    task.active = task.canceled = task.loaded = False
    task.speed_deg_s = None
    task.kind = task.run_id = task.label = task.stage = task.error = ""
    task.handles, task.waiters = [], []
    task.pending_goals = set()
    task.payload_file = tmp_path/"payload.json"
    return task


def test_canceled_prepare_cannot_begin_and_older_cleanup_cannot_cancel_new_run(tmp_path):
    task = inert_task(tmp_path)
    run = task.prepare({"kind": "pickup_test"})
    task.stop(run_id="obsolete")
    assert not task.canceled
    task.stop(run_id=run["runId"])
    task.owner.halt.assert_called_once()
    with pytest.raises(ValueError): task.begin({"runId": run["runId"]})


def test_unreleased_payload_blocks_new_cycle_until_explicit_open_disarmed_reset(tmp_path):
    task = inert_task(tmp_path)
    task.payload(True)
    with pytest.raises(ValueError): task.prepare({"kind": "pickup_test"})
    with pytest.raises(ValueError): task.reset()
    task.owner.mode = "disabled"
    assert task.reset()["accepted"]
    assert not task.payload_file.exists()


def test_pickup_fixture_only_requirement_is_explicit():
    from robotending.operator.handling import KINDS
    assert set(KINDS["pickup_test"]) == {"fixture"}


def test_manual_point_is_only_a_search_hint_and_accepts_measured_table_height():
    hint = search_from_record(dict(source="manual-search", frame="base_link", confirmed=True,
                                  searchPoint=[.3, 0., .7]))
    assert hint.board is None
    observed = np.eye(4); observed[0, 3] = .32
    hint.confirm(observed)  # Stored radar Z is not a measured tabletop height.
    observed[:3, 3] = [0., .4, .03]
    hint.confirm(observed)
    observed[2, 3] = .8
    with pytest.raises(ValueError): hint.confirm(observed)


@pytest.mark.parametrize("visible_after_tilt", [True, False])
def test_manual_search_aligns_raises_and_looks_down_without_initial_tags(monkeypatch, visible_after_tilt):
    import asyncio
    from robotending.operator import handling as implementation
    calls = []
    q = np.zeros(6)
    model = SimpleNamespace(offset=np.zeros(3), basis=np.eye(3), camera=lambda joints:
        (np.array([.3, 0., .2+joints[1]]), cv2.Rodrigues(np.array([0., joints[3], 0.]))[0], None, None))
    def inverse(_model, start, pose, _limits):
        result = start.copy(); result[1] = pose[2, 3]-.2
        result[3] = cv2.Rodrigues(pose[:3, :3])[0][1, 0]
        return result
    monkeypatch.setattr(implementation, "inverse", inverse)
    task = Handling.__new__(Handling)
    task.owner = SimpleNamespace(snapshot_model=model, snapshot_limits=[(-3.,3.)]*6)
    async def move(target, **options):
        nonlocal q
        calls.append(task.stage)
        if np.shape(target) == (4,4):
            assert options.get("cartesian")
            q = inverse(model,q,target,None)
        else: q = np.array(target)
    task.motion = SimpleNamespace(q=lambda:q.copy(), move=move)
    async def compute(operation,*args): return operation(*args)
    task.compute = compute
    board = np.eye(4); board[0, 3] = .3
    async def observe(*args, **options):
        calls.append("observe")
        if visible_after_tilt and "searching" in calls: return board.copy()
        raise ValueError("no tags")
    monkeypatch.setattr(implementation, "localize", observe)
    from robotending.operator.handling_view import TagsMissing
    async def sample(*args, **kwargs):
        calls.append("sample")
        if not visible_after_tilt or "searching" not in calls: raise TagsMissing("no tags")
    async def center(*args): calls.append("center")
    task.view = SimpleNamespace(sample=sample, center=center, search_interrupt=lambda _: lambda: False)
    hint = search_from_record(dict(source="manual-search", frame="base_link", confirmed=True,searchPoint=[.3,0,.7]))
    if visible_after_tilt:
        np.testing.assert_allclose(asyncio.run(task.find(hint)), board)
    else:
        with pytest.raises(ValueError, match="低头搜索后"): asyncio.run(task.find(hint))
    assert calls[:5] == ["aligning", "sample", "raising", "sample", "searching"]
    if visible_after_tilt: assert calls[-2:] == ["sample", "observe"]
    assert model.camera(q)[0][2] == pytest.approx(.28)
    assert model.camera(q)[1][2,2] < 1  # Head tilted, without lowering the TCP.


def test_losing_fixture_and_closing_to_empty_target_stops_the_cycle(tmp_path):
    task = inert_task(tmp_path)
    task.prepare({"kind": "pickup_test"})
    task.stage = "lifting"
    task.loaded = True
    task.owner.joints["finger_left"] = .035/2
    task.poll(time.monotonic())
    assert task.canceled and "夹持开口改变" in task.error
    task.owner.halt.assert_called_once()


@pytest.mark.parametrize("contact", [True, False, "save_error", "relocalize"])
@pytest.mark.parametrize("manual", [True, False])
def test_executor_returns_fixture_only_after_confirmed_grip_and_preserves_failed_contact(tmp_path, monkeypatch, contact, manual):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.task import Future
    from robotending.operator import handling as implementation
    calls = []
    configured = {"speed":6.5,"reads":0}
    def load_speed():
        configured["reads"] += 1
        return configured["speed"]
    monkeypatch.setattr(implementation,"HandlingSettings",lambda:SimpleNamespace(load=load_speed))
    class Motion:
        def __init__(self, task): self.task = task
        def ready(self): return True
        def q(self): return np.zeros(6)
        async def move(self, target, **options):
            assert self.task.speed_deg_s == 6.5
            configured["speed"] = 3.  # A later database change cannot change this run.
            calls.append((self.task.stage, np.array(target)))
        async def grip(self, opening):
            calls.append(("grip", opening))
            if opening < .05 and not contact: raise ValueError("empty grip")
            self.task.owner.joints["finger_left"] = opening/2 if opening > .05 else .020
    class View:
        def __init__(self, task): self.task = task
        async def center(self, required):
            assert required == (0,)
            calls.append(("center_tag0", None))
    class Entry:
        def __init__(self, task, board): self.task, self.board = task, board
        async def run(self):
            np.testing.assert_allclose(self.board, saved["boardTransform"])
            if contact == "relocalize" and self.board[0,3] == .25:
                raise implementation.LocationChanged("夹具移动")
            self.task.set_stage("inserting", "入槽")
            await self.task.motion.move(grip_pose(self.board), cartesian=True)
            return self.board.copy()
    class Scene:
        def __init__(self, task): pass
        def ready(self): return True
        async def setup(self, *a, **k): pass
        async def search(self): calls.append(("search_scene", None))
        async def contacts(self, *a): pass
        async def attach(self): calls.append(("attached", None))
        async def detach(self, *a): calls.append(("detached", None))
    monkeypatch.setattr(implementation, "HandlingMotion", Motion)
    monkeypatch.setattr(implementation, "HandlingScene", Scene)
    monkeypatch.setattr(implementation, "HandlingView", View)
    monkeypatch.setattr(implementation, "Entry", Entry)
    context = rclpy.context.Context(); context.init(domain_id=189)
    node = Node("handling_test", context=context)
    executor = SingleThreadedExecutor(context=context); executor.add_node(node)
    inert = inert_task(tmp_path).owner
    for name in ("vision", "joints", "size", "joints_at", "mode", "availability", "joint_history"):
        setattr(node, name, getattr(inert, name))
    node.halt = lambda: setattr(node, "mode", "hold")
    node.snapshot_model = SimpleNamespace(offset=np.zeros(3),basis=np.eye(3),
        camera=lambda q:(np.array([.30,0,.25]),np.eye(3),None,None))
    async def instant(*a, **k): return None
    board = np.eye(4); board[0, 3] = .25
    record = dict(frame="base_link", family="25h9", tagId=2, tagSizeMm=40.,
                  transform=(board@TAG_CAD[2]).tolist(), camera="ugreen")
    if manual:
        record = dict(source="manual-search", frame="base_link", confirmed=True,searchPoint=[.25,0.,.6])
    saved = {}
    def save_visual_fixes(expected, fixes):
        previous = {**record, "visualFix": saved} if saved else record
        assert expected == {"fixture": previous} and list(fixes) == ["fixture"]
        if contact == "save_error": raise ValueError("database offline")
        saved.update(fixes["fixture"])
        calls.append(("saved", None))
    node.locations = SimpleNamespace(store=SimpleNamespace(load=lambda: {"fixture":record}, save_visual_fixes=save_visual_fixes))
    def mode(_):
        node.mode="rviz"
        result=Future(executor=executor); result.set_result(SimpleNamespace(success=True)); return result
    node.service_clients={"mode":SimpleNamespace(call_async=mode)}
    task=Handling(node); task.payload_file=tmp_path/"payload.json"
    async def find(hint, **options):
        assert (hint.board is None) == manual
        calls.append(("located", None))
        task.observation = dict(boardTransform=board.tolist(), dockTransform=board.tolist())
        return board.copy()
    task.find=find
    async def reacquire(task):
        new = board.copy()
        new[0,3] += .025
        task.observation = dict(boardTransform=new.tolist(), dockTransform=board.tolist())
        return new
    monkeypatch.setattr(implementation, "localize", reacquire)
    task.pause=instant
    timer=node.create_timer(.01, lambda:(setattr(node,"joints_at",time.monotonic()),task.poll(time.monotonic())))
    try:
        token=task.prepare({"kind":"pickup_test"})["runId"]
        task.begin({"runId":token})
        executor.spin_until_future_complete(task.running,timeout_sec=5)
        assert task.running.done()
        stages=[stage for stage,_ in calls]
        if contact == "save_error":
            assert "database offline" in task.error and "grip" not in stages
            return
        assert stages.index("located") < stages.index("saved") < stages.index("grip") < stages.index("inserting")
        assert next(value for stage,value in calls if stage=="grip") == .057
        assert configured["reads"] == 1 and task.speed_deg_s == 6.5
        if contact:
            assert task.stage=="complete"
            if contact == "relocalize":
                assert stages.count("saved") == 2
                assert saved["boardTransform"][0][3] == pytest.approx(.275)
                inserted = next(value for stage,value in calls if stage == "inserting")
                np.testing.assert_allclose(inserted, grip_pose(np.array(saved["boardTransform"])))
            assert stages.index("attached") < stages.index("lifting") < stages.index("retracting") < stages.index("placing")
            assert stages.index("placing") < stages.index("detached") < stages.index("retreating")
            assert not task.payload_file.exists()
        else:
            assert task.canceled and "empty grip" in task.error
            assert "lifting" not in stages and "retracting" not in stages
            assert [value for stage,value in calls if stage=="grip"] == [.057,.035]
            assert task.payload_file.exists()
    finally:
        task.close(); node.destroy_timer(timer); executor.shutdown(); node.destroy_node(); context.try_shutdown()


def test_visible_but_invalid_pose_does_not_restart_downward_search(monkeypatch):
    import asyncio
    task = Handling.__new__(Handling)
    task.owner = SimpleNamespace(snapshot_model=SimpleNamespace(offset=np.zeros(3),basis=np.eye(3),
        camera=lambda q:(np.array([.3,0,.3]),np.eye(3),None,None)),snapshot_limits=[(-3,3)]*6)
    moves=[]
    async def move(*args,**kwargs): moves.append(task.stage)
    async def visible(*args,**kwargs): return object()
    async def invalid(*args, **kwargs): raise ValueError("已识别 AprilTag，但定位未通过：CAD 不匹配")
    task.motion=SimpleNamespace(q=lambda:np.zeros(6),move=move)
    task.view=SimpleNamespace(sample=visible,center=visible)
    monkeypatch.setattr("robotending.operator.handling.localize", invalid)
    hint=search_from_record(dict(source="manual-search",frame="base_link",confirmed=True,searchPoint=[.3,0,.7]))
    with pytest.raises(ValueError,match="已识别 AprilTag，但定位未通过"):
        asyncio.run(task.find(hint))
    assert moves == ["aligning"]
