"""Multi-view corner geometry, including the deployed station's reported tilt."""
import asyncio
import math
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock

import numpy as np
import pytest

from robotending.operator.handling_geometry import TAG_CORNERS, tag_mount
from robotending.operator.handling_localization import MoreViews, Sight, localize, solve
from robotending_core.arm.robot_model import compose_transform


def observation(pose, origin, turns, ids=(0,2)):
    xyz = []
    for i in ids:
        mount = pose @ tag_mount(i, turns[i])
        xyz.extend(TAG_CORNERS @ mount[:3,:3].T + mount[:3,3])
    rays = np.asarray(xyz) - origin
    return Sight(origin, rays / np.linalg.norm(rays, axis=1)[:,None])


BASE = compose_transform((.32, .06, .04), (math.radians(13.8), 0., math.radians(58)))
ORIGINS = np.array([[.38,-.15,.21], [.405,-.15,.22], [.35,-.15,.22], [.40,-.14,.25]])


@pytest.mark.parametrize("turn0",range(4))
@pytest.mark.parametrize("turn2",range(4))
def test_multiview_grasp_at_measured_tilt_and_bearing(turn0,turn2):
    turns = {0:turn0,2:turn2}
    sights = [observation(BASE, origin, turns) for origin in ORIGINS]
    pose, dock_pose, actual_turns, uncertainty = solve(sights, (0,2), None)
    np.testing.assert_allclose(pose, BASE, atol=1e-8)
    np.testing.assert_allclose(dock_pose, BASE, atol=1e-8)
    assert actual_turns == turns and uncertainty < 1e-8
    dock = [observation(BASE, origin, turns, (2,)) for origin in ORIGINS]
    dest, _, _, _ = solve(dock, (2,), turns)
    np.testing.assert_allclose(dest, BASE, atol=1e-8)


def test_repeated_still_or_inconsistent_views_cannot_trigger_grasp():
    turns = {0:0,2:0}
    sight = observation(BASE, ORIGINS[0], turns)
    with pytest.raises(MoreViews): solve([sight]*4, (0,2), None)
    moved = BASE.copy()
    moved[0,3] += .05
    sights = [observation(BASE, p, turns) for p in ORIGINS]
    sights[-1] = observation(moved, ORIGINS[-1], turns)
    with pytest.raises(MoreViews): solve(sights, (0,2), None)


def test_seated_cassette_shift_does_not_force_its_pose_onto_the_dock():
    turns = {0:0, 2:1}
    cassette = BASE @ compose_transform((.0067, 0, 0))
    sights = []
    for origin in ORIGINS:
        part = observation(cassette, origin, turns, (0,))
        dock = observation(BASE, origin, turns, (2,))
        sights.append(Sight(origin, np.vstack([part.rays, dock.rays])))
    part_pose, dock_pose, selected, _ = solve(sights, (0,2), None)
    assert selected == turns
    np.testing.assert_allclose(part_pose, cassette, atol=1e-8)
    np.testing.assert_allclose(dock_pose, BASE, atol=1e-8)


def test_localization_recovers_after_target_moves_between_views(monkeypatch):
    from robotending.operator import handling_localization as module
    model = NS(basis=np.eye(3),offset=np.zeros(3),
               camera=lambda q:(np.array([.20,-.15,.21]),np.eye(3),None,None))
    turns = {0:2,2:1}
    old = BASE.copy()
    old[0,3] -= .06
    samples = [observation(old, ORIGINS[0], turns)] + [
        observation(BASE, p, turns) for p in [*ORIGINS[1:], ORIGINS[0]+[0,0,.05]]]
    fake = AsyncMock(side_effect=samples)
    monkeypatch.setattr(module, 'capture', fake)
    task = NS(owner=NS(snapshot_model=model),motion=NS(q=lambda:np.zeros(6), move=AsyncMock()),
              view=NS(center=AsyncMock()),set_stage=lambda *a:None)
    measured = asyncio.run(localize(task))
    np.testing.assert_allclose(measured, BASE, atol=1e-8)
    assert fake.await_count == 5 and task.tag_turns == turns
    assert task.observation["measuredTiltDeg"] == pytest.approx(13.8)
