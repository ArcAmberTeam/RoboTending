"""Synthetic camera/arm feedback exercises the closed-loop ROS handling seam.

A Cartesian test arm isolates image-control signs and recovery decisions. Real
Jazzy cancellation and collision planning are covered by the action/scene tests.
"""
import asyncio
import math
import time
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from robotending.operator import handling_view as implementation
from robotending.operator.handling_view import HandlingView, TagsMissing, approach_step, frame_view


def pose(q):
    value = np.eye(4)
    value[:3, :3] = cv2.Rodrigues(q[3:])[0]
    value[:3, 3] = q[:3]
    return value


def solve(_model, _start, value, _limits):
    return np.r_[value[:3, 3], cv2.Rodrigues(value[:3, :3])[0].reshape(3)]


class Camera:
    def __init__(self, arm, offset):
        self.arm, self.offset = arm, np.array(offset, dtype=float)
        self.serial = 0
        self.missing = self.stale = False

    def current(self, frame, **options): return not self.stale

    @property
    def tags(self):
        self.serial += 1
        camera = pose(self.arm.q)
        tags = []
        for identifier, dy in [(0, -.03), (2, .03)]:
            world = np.array([[-.02,-.02,0],[.02,-.02,0],[.02,.02,0],[-.02,.02,0]])
            world += self.offset+[0, dy, .5]
            relative = (world-camera[:3, 3])@camera[:3, :3]
            pixels = relative[:, :2]/relative[:, 2, None]*462+[320,240]
            tags.append(NS(id=identifier, corners=[NS(x=x,y=y) for x,y in pixels], size_px=40.))
        return NS(frame_valid=True, family="25h9", image_width=640, image_height=480,
            header=NS(stamp=NS(sec=1,nanosec=self.serial)), detections=tags[:1] if self.missing else tags)


class Owner:
    focal = 462.
    snapshot_limits = [(-3,3)]*6
    def __init__(self, arm, offset):
        self.arm = arm
        self.vision = Camera(arm, offset)
        self.snapshot_model = NS(basis=np.eye(3),offset=np.zeros(3),
            camera=lambda q: (q[:3],cv2.Rodrigues(q[3:])[0],None,None))
    @property
    def joint_history(self):
        return [(time.monotonic()-age,self.arm.q.copy()) for age in (.2,.1,0)]


class Task:
    def __init__(self, offset, event=None):
        self.q = np.zeros(6)
        self.owner = Owner(self, offset)
        self.motion = NS(q=lambda:self.q.copy(),move=self.move)
        self.stage, self.event, self.calls = "", event, []
        self.view = HandlingView(self)
    def set_stage(self, stage, label): self.stage = stage
    async def pause(self, seconds): await asyncio.sleep(.001)
    async def compute(self, operation, *args): return operation(*args)
    async def move(self, target, *, cartesian=False, interrupt=None):
        assert cartesian  # Corrections cannot bypass collision-checked paths.
        start = pose(self.q)
        if interrupt and interrupt(): return False
        if self.stage == "approaching" and self.event:
            event, self.event = self.event, None
            halfway = approach_step(start,target)
            halfway[:3,3] = (start[:3,3]+halfway[:3,3])/2
            self.q = solve(None,None,halfway,None)
            if event == "edge": self.owner.vision.offset[0] = .28
            elif event == "missing": self.owner.vision.missing = True
            elif event == "stale": self.owner.vision.stale = True
            assert interrupt()
            self.calls.append(("interrupted",start.copy(),pose(self.q)))
            return False
        self.q = solve(None,None,target,None)
        self.calls.append((self.stage,start.copy(),pose(self.q)))
        if self.stage == "adjusting_view": self.owner.vision.missing = False
        return True


@pytest.mark.parametrize("offset", [( .27,0,0),(-.27,0,0),(0,.18,0),(0,-.18,0)])
def test_real_projection_centers_in_all_directions_without_moving_tcp(monkeypatch,offset):
    monkeypatch.setattr(implementation,"inverse",solve)
    task = Task(offset)
    before = task.view.current()
    assert not before.centered
    result = asyncio.run(task.view.center())
    assert result.centered and np.linalg.norm(result.error) < np.linalg.norm(before.error)
    np.testing.assert_allclose(task.q[:3],0,atol=1e-12)
    for _,start,end in task.calls:
        angle = np.linalg.norm(cv2.Rodrigues(end[:3,:3]@start[:3,:3].T)[0])
        assert angle <= math.radians(2)+1e-8


@pytest.mark.parametrize("event", ["edge","missing"])
def test_approach_corrects_and_continues_same_run(monkeypatch,event):
    monkeypatch.setattr(implementation,"inverse",solve)
    task = Task((.18,0,0),event=event)
    target = pose(np.array([0,0,.04,0,.5,0]))
    asyncio.run(task.view.approach(target))
    np.testing.assert_allclose(pose(task.q),target,atol=1e-6)
    stages = [stage for stage,_,_ in task.calls]
    assert stages[0] == "interrupted"
    assert "centering" in stages and stages[-1] == "approaching"
    assert task.view.current().margin >= .1
    if event == "edge":
        assert "adjusting_view" not in stages  # Still visible: correct immediately, no unconditional retreat.
    else:
        assert stages[1] == "adjusting_view"
        np.testing.assert_allclose(task.calls[1][2], task.calls[0][1])
    for stage,start,end in task.calls:
        if stage == "approaching":
            assert np.linalg.norm(end[:3,3]-start[:3,3]) <= .005+1e-8
            assert np.linalg.norm(cv2.Rodrigues(end[:3,:3]@start[:3,:3].T)[0]) <= math.radians(2)+1e-8


def test_stale_camera_never_triggers_blind_recovery(monkeypatch):
    monkeypatch.setattr(implementation,"inverse",solve)
    task = Task((.18,0,0),event="stale")
    with pytest.raises(ValueError, match="相机反馈中断"):
        asyncio.run(task.view.approach(pose(np.array([0,0,.04,0,.5,0]))))
    assert [stage for stage,_,_ in task.calls] == ["interrupted"]


def test_failed_centering_cannot_repeat_without_bound(monkeypatch):
    monkeypatch.setattr(implementation,"inverse",solve)
    task = Task((.27,0,0))
    async def stalled(*args, **kwargs): task.calls.append("stalled")
    task.motion.move = stalled
    with pytest.raises(ValueError, match="对中未产生预期进展"):
        asyncio.run(task.view.center())
    assert len(task.calls) == 3


def test_search_requires_two_new_complete_frames_not_two_polls():
    task = Task((0,0,0))
    frame = task.owner.vision.tags
    task.owner.vision = NS(tags=frame,current=lambda *a,**k:True)
    found = task.view.search_interrupt()
    assert not found() and not found()
    frame.header.stamp.nanosec += 1
    assert found()
    frame.detections.pop()
    assert not found()
    with pytest.raises(TagsMissing): frame_view(frame)


@pytest.mark.parametrize("offset", [(160.,0.),(-160.,0.),(0.,130.),(0.,-130.)])
@pytest.mark.parametrize("depth", [.15,.3,.5])
def test_actual_camera_mount_turns_pair_toward_image_center(offset,depth):
    from robotending.arm.contract import arm_description, ARM, joint_limits
    from robotending.approach.snapshot_approach import camera_model
    from robotending.operator.handling_geometry import inverse, tcp
    from robotending.operator.handling_view import center_pose, TagView
    model=camera_model(arm_description(),ARM,dict(camera_axes_tcp=[-2,-3,1],
        camera_mount_rpy_rad=[.065538,-.091346,.004085],camera_offset_tcp_m=[-.0443,-.006,.044]))
    q=np.radians([10.,-40.,-55.,13.,30.,5.])
    camera,basis,_,_=model.camera(q)
    pixels=np.array([[-15,-30],[15,-30],[15,30],[-15,30]])+offset+[320,240]
    world=camera+np.c_[(pixels-[320,240])/462.*depth,np.full(4,depth)]@basis.T
    current=TagView(pixels,640,480,1)
    corrected=center_pose(model,q,current,462.)
    np.testing.assert_allclose(corrected[:3,3],tcp(model,q)[0][:3,3],atol=1e-12)
    solved=inverse(model,q,corrected,joint_limits())
    camera,basis,_,_=model.camera(solved)
    projected=(world-camera)@basis
    projected=projected[:,:2]/projected[:,2,None]*462+[320,240]
    after=TagView(projected,640,480,2)
    assert np.linalg.norm(after.error) < np.linalg.norm(current.error)
    assert np.linalg.norm(tcp(model,solved)[0][:3,3]-tcp(model,q)[0][:3,3]) < .001  # Existing IK convergence bound.
