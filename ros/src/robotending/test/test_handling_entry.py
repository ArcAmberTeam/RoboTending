"""A moving synthetic camera covers predicted occlusion without hardware."""
import asyncio
import math
import time
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from robotending.operator.handling import Handling
from robotending.operator.handling_entry import Entry
from robotending.operator.handling_geometry import TAG_CAD, grip_pose, look_pose, tcp
from robotending.operator.handling_view import frame_view


def projected_frame(board, camera, optical, serial):
    corners = np.array([[-.02,.02,0],[.02,.02,0],[.02,-.02,0],[-.02,-.02,0]])
    detections = []
    for identifier, mount in TAG_CAD.items():
        tag = board@mount
        relative = (corners@tag[:3,:3].T+tag[:3,3]-camera)@optical
        if np.min(relative[:,2]) <= .04 or tag[:3,2]@(camera-tag[:3,3]) <= 0: continue
        pixels = relative[:,:2]/relative[:,2,None]*462+[320,240]
        edges = np.linalg.norm(np.roll(pixels,-1,axis=0)-pixels,axis=1)
        if np.min(edges) < 20 or np.any(pixels < 2) or np.any(pixels > [638,478]): continue
        detections.append(NS(id=identifier,size_px=float(np.max(edges)),
            corners=[NS(x=x,y=y) for x,y in pixels]))
    return NS(frame_valid=True,family="25h9",image_width=640,image_height=480,detections=detections,
              header=NS(stamp=NS(sec=1,nanosec=serial)))


class Rig:
    focal = 462.
    tag_turns = {0:0,2:0}
    def __init__(self, event=None):
        self.owner = self
        self.event, self.serial, self.calls = event, 0, []
        self.stale = False
        self.board = np.eye(4)
        self.board[0,3] = .3
        self.observation = {"dockTransform": self.board.tolist()}
        self.snapshot_model = NS(offset=np.array([-.0443,-.006,.044]),
            basis=np.array([[0,0,1],[-1,0,0],[0,-1,0]]),camera=self.camera)
        self.pose = look_pose(self.board,self.snapshot_model,elevation=.12,distance=.10)
        self.joints = {"finger_left":.0285}
        self.vision = self
        self.motion = NS(q=lambda:self.pose.copy(),move=self.move)
        self.view = NS(sample=self.sample)
        self.hidden_frames = 0
    def camera(self, pose):
        return (pose[:3,3]+pose[:3,:3]@self.snapshot_model.offset,
                pose[:3,:3]@self.snapshot_model.basis,None,None)
    @property
    def joint_history(self): return [(time.monotonic()-age,self.pose.copy()) for age in (.1,.05,0)]
    def recent_stamp(self, stamp): return time.monotonic()
    def stamp(self, header): return header.stamp.nanosec
    def current(self, frame, **kwargs): return not self.stale
    @property
    def tags(self):
        self.serial += 1
        camera,optical,_,_ = self.camera(self.pose)
        frame = projected_frame(self.board,camera,optical,self.serial)
        if self.event == "missing": frame.detections = []
        if self.event == "moved":
            for tag in frame.detections:
                for corner in tag.corners: corner.x += 45
        if not frame.detections: self.hidden_frames += 1
        return frame
    def set_stage(self, stage, label): self.stage = stage
    async def pause(self, seconds): pass
    async def sample(self, required): return frame_view(self.tags,required)
    async def move(self, target, *, via=(), cartesian=False, interrupt=None):
        assert cartesian and len(via) == 2
        self.calls.append((via,target))
        for destination in (*via,target):
            start = self.pose.copy()
            rotation = cv2.Rodrigues(destination[:3,:3]@start[:3,:3].T)[0].reshape(3)
            for fraction in np.linspace(0,1,80):
                self.pose[:3,3] = start[:3,3]+fraction*(destination[:3,3]-start[:3,3])
                self.pose[:3,:3] = cv2.Rodrigues(rotation*fraction)[0]@start[:3,:3]
                if self.event == "stale": self.stale = True
                if interrupt(): return False
        if self.event == "short": self.pose[2,3] += .003
        if self.event == "closed": self.joints["finger_left"] = .025
        return True


def test_entry_allows_predicted_tag_loss_but_finishes_at_measured_slots():
    rig = Rig()
    result = asyncio.run(Entry(rig,rig.board).run())
    np.testing.assert_allclose(result,rig.board)
    np.testing.assert_allclose(rig.pose,grip_pose(rig.board),atol=1e-9)
    assert rig.hidden_frames >= 2
    assert len(rig.calls) == 1  # No action/settle/restart per small interpolation step.
    front,above = rig.calls[0][0]
    assert front[2,3] == above[2,3]
    assert np.linalg.norm(front[:3,3]-above[:3,3]) == pytest.approx(.04)


@pytest.mark.parametrize("event,message",[("missing","AprilTag"),("moved","偏移"),
    ("stale","反馈中断"),("short","尚未到达"),("closed","完全张开")])
def test_missing_or_invalid_feedback_never_counts_as_grasp_arrival(event,message):
    rig = Rig(event)
    with pytest.raises(ValueError,match=message): asyncio.run(Entry(rig,rig.board).run())


def test_actual_camera_pitch_is_removed_from_table_tilt():
    from robotending.arm.contract import arm_description,ARM,joint_limits
    from robotending.approach.snapshot_approach import camera_model
    from robotending.operator.handling_geometry import inverse
    from robotending.operator.handling_view import HandlingView
    from robotending_core.arm.robot_model import compose_transform
    model = camera_model(arm_description(),ARM,dict(camera_axes_tcp=[-2,-3,1],
        camera_mount_rpy_rad=[.065538,-.091346,.004085],camera_offset_tcp_m=[-.0443,-.006,.044]))
    board = compose_transform((.35,0,0),(0,0,-math.pi/2))
    q = inverse(model,np.zeros(6),look_pose(board,model,elevation=.20,distance=.12),joint_limits())
    camera,optical,_,_ = model.camera(q)
    assert -optical[2,2] > math.sin(math.radians(50))
    frame = projected_frame(board,camera,optical,1)
    assert len(frame.detections) == 2
    owner = NS(snapshot_model=model,focal=462.,recent_stamp=lambda _:time.monotonic(),
        vision=NS(tags=frame,current=lambda *a,**k:True,stamp=lambda h:h.stamp.nanosec))
    task = Handling.__new__(Handling);task.owner=owner;task.view=HandlingView(task)
    async def pause(_):
        frame.header.stamp.nanosec += 1
        owner.joint_history = [(time.monotonic()-age,q.copy()) for age in (.2,.1,0)]
    task.pause = pause
    from robotending.operator.handling_localization import capture
    from robotending.operator.handling_geometry import TAG_CORNERS
    sight = asyncio.run(capture(task, (0,2)))
    np.testing.assert_allclose(sight.origin, camera)
    mount = board @ TAG_CAD[0]
    directions = TAG_CORNERS @ mount[:3,:3].T + mount[:3,3] - camera
    np.testing.assert_allclose(sight.rays[:4], directions/np.linalg.norm(directions, axis=1)[:,None], atol=1e-6)
