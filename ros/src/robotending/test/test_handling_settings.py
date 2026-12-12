"""MySQL read semantics, per-run speed, trajectory timing and full-open gate."""
import asyncio
import math
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robotending.operator.handling import Handling
from robotending.operator.handling_motion import HandlingMotion, retime
from robotending.operator.handling_settings import HandlingSettings, validate_speed
from robotending.operator.motion import ARM


class DB:
    def __init__(self,row): self.row=row
    def __enter__(self): return self
    def __exit__(self,*a): pass
    def cursor(self): return self
    def execute(self,query): assert "SELECT speed_deg_s" in query
    def fetchone(self): return self.row


def test_ros_reloads_the_mysql_value_and_never_uses_a_stale_cache():
    db=DB(None); settings=HandlingSettings(lambda:db)
    assert settings.load()==14.
    db.row=(6.5,); assert settings.load()==6.5
    db.row=(3.,); assert settings.load()==3.
    db.row=(15.,)
    with pytest.raises(ValueError): settings.load()
    def unavailable(): raise OSError("offline")
    with pytest.raises(ValueError,match="MySQL"): HandlingSettings(unavailable).load()


@pytest.mark.parametrize("value",[0.,14.1,True,None,math.nan,math.inf,"4"])
def test_invalid_speed_cannot_reach_retiming(value):
    with pytest.raises(ValueError): validate_speed(value)


@pytest.mark.parametrize("speed",[1.,4.,6.5,10.,14.])
@pytest.mark.parametrize("fine",[False,True])
def test_saved_speed_controls_trajectory_duration(speed,fine):
    model=NS(offset=np.zeros(3),basis=np.eye(3),camera=lambda q:(np.zeros(3),np.eye(3),None,None))
    trajectory=JointTrajectory(joint_names=list(ARM),points=[
        JointTrajectoryPoint(positions=[v,0.,0.,0.,0.,0.]) for v in (0.,.05,.1)])
    timed,duration=retime(trajectory,np.zeros(6),[(-1.,1.)]*6,model,cartesian=fine,speed_deg_s=speed)
    assert duration > .1+.1/math.radians(speed*(.5 if fine else 1.))
    positions=np.array([p.positions for p in timed.points])
    times=np.array([p.time_from_start.sec+p.time_from_start.nanosec/1e9 for p in timed.points])
    velocities=np.diff(positions,axis=0)/np.diff(times)[:,None]
    limit=math.radians(min(10., speed*(.5 if fine else 1.)))
    assert np.max(np.abs(velocities)) <= limit+1e-6
    assert abs(velocities[0,0]) < limit*.05 and abs(velocities[-1,0]) < limit*.05
    assert np.all(np.diff(positions[:,0])>=-1e-12)
    np.testing.assert_allclose(positions[-1],[.1,0,0,0,0,0])


@pytest.mark.parametrize("opening,reached,success",[(.057,True,True),(.055,True,False),(.057,False,False)])
def test_approach_requires_confirmed_maximum_gripper_opening(opening,reached,success):
    commands=[]
    async def action(client,goal,seconds):
        commands.append(goal.opening_m)
        return NS(reached=reached,opening_m=opening)
    motion=HandlingMotion.__new__(HandlingMotion)
    motion.task=NS(action=action); motion.gripper=object()
    if success: asyncio.run(motion.grip(.057))
    else:
        with pytest.raises(ValueError,match="未完全张开"): asyncio.run(motion.grip(.057))
    assert commands==[.057]


def test_unreadable_database_aborts_before_any_motion_or_opening():
    task=Handling.__new__(Handling)
    task.settings=NS(load=Mock(side_effect=ValueError("MySQL offline")))
    async def compute(operation,*args): return operation(*args)
    task.compute=compute; task.stop=Mock(); task.canceled=False
    task.owner=NS(service_clients={"mode":Mock()},locations=Mock())
    task.motion=Mock()
    asyncio.run(task.run())
    task.stop.assert_called_once_with("MySQL offline")
    task.owner.service_clients["mode"].call_async.assert_not_called()
    task.motion.grip.assert_not_called(); task.motion.move.assert_not_called()
