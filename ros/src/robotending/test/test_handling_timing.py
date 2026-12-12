"""Smooth start/stop and corner behavior on the existing driver interface."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint

from robotending.operator.handling_motion import retime
from robotending.operator.motion import ARM
from robotending.arm.real_arm import interpolate


@pytest.mark.parametrize("path",[
    [[0,0],[.02,.01],[.04,.02],[.06,.03]],
    [[0,0],[.03,0],[.03,.03],[.03,0]],
])
def test_driver_samples_preserve_checked_path_and_bound_speed_changes(path):
    values=[np.r_[q,np.zeros(4)] for q in path]
    original=JointTrajectory(joint_names=list(ARM),points=[JointTrajectoryPoint(positions=q.tolist()) for q in values])
    model=NS(offset=np.zeros(3),basis=np.eye(3),camera=lambda q:(np.zeros(3),np.eye(3),None,None))
    timed,duration=retime(original,values[0],[(-1,1)]*6,model,speed_deg_s=4.)
    points=[(p.time_from_start.sec+p.time_from_start.nanosec/1e9,tuple(p.positions)) for p in timed.points]
    for value in values:
        assert min(np.linalg.norm(np.array(q)-value) for _,q in points)<1e-8
    for _,q in points:
        # Every command lies on an original checked segment, not a corner cut.
        distances=[]
        for a,b in zip(values,values[1:]):
            fraction=np.clip((np.array(q)-a)@(b-a)/((b-a)@(b-a)),0,1)
            distances.append(np.linalg.norm(np.array(q)-(a+fraction*(b-a))))
        assert min(distances)<1e-8
    samples=np.array([interpolate([(0.,tuple(values[0])),*points],float(t))
        for t in np.arange(0,duration+.2,.05)])
    velocity=np.diff(samples,axis=0)/.05
    acceleration=np.diff(velocity,axis=0)/.05
    assert np.max(np.abs(velocity))<=math.radians(4)+1e-6
    assert np.max(np.abs(acceleration))<=math.radians(4)*1.15
    np.testing.assert_allclose(samples[-1],values[-1])


def test_many_collinear_waypoints_do_not_restart_at_each_knot():
    original=JointTrajectory(joint_names=list(ARM),points=[
        JointTrajectoryPoint(positions=[float(v),0.,0.,0.,0.,0.]) for v in np.linspace(0,.2,30)])
    model=NS(offset=np.zeros(3),basis=np.eye(3),camera=lambda q:(np.zeros(3),np.eye(3),None,None))
    timed,duration=retime(original,np.zeros(6),[(-1,1)]*6,model,speed_deg_s=4.)
    points=[(p.time_from_start.sec+p.time_from_start.nanosec/1e9,tuple(p.positions)) for p in timed.points]
    samples=np.array([interpolate(points,float(t)) for t in np.arange(duration*.35,duration*.65,.05)])
    assert np.min(np.diff(samples[:,0])/.05)>math.radians(2.5)


def test_uneven_collinear_planner_knots_keep_a_steady_cruise_at_new_base_rate():
    # Alternate long and very short samples along the same straight line.
    q = np.cumsum([0.] + [.020, .0004]*85)
    original = JointTrajectory(joint_names=list(ARM),points=[
        JointTrajectoryPoint(positions=[v,0.,0.,0.,0.,0.]) for v in q])
    model=NS(offset=np.zeros(3),basis=np.eye(3),camera=lambda q:(np.zeros(3),np.eye(3),None,None))
    timed,total=retime(original,np.zeros(6),[(-2,2)]*6,model,speed_deg_s=14.)
    points=[(p.time_from_start.sec+p.time_from_start.nanosec/1e9,tuple(p.positions)) for p in timed.points]
    t=np.arange(0,total+.2,.05)
    positions=np.array([interpolate([(0.,tuple(np.zeros(6))),*points],at)[0] for at in t])
    velocities=np.diff(positions)/.05
    assert velocities.max() <= math.radians(10)+1e-6
    assert np.max(np.abs(np.diff(velocities)/.05)) <= math.radians(4)*1.15
    # The commanded speed must not dip at each small planner knot.
    middle = velocities[(t[:-1] > total*.4) & (t[:-1] < total*.6)]
    assert middle.min() > .9*middle.max()
