"""Differential six-axis approach with a measured progress limit."""

from dataclasses import dataclass
import math

import numpy as np


ALIGNMENT_PX = 15.0
COMBINED_BEARING_LIMIT = math.tan(math.radians(15.0))
STOP_MARGIN_M = 0.018
NEARBY_MIN_CLEARANCE_M = 0.020
MAX_CAMERA_STEP_M = 0.003
MAX_UNVERIFIED_TRAVEL_M = 0.012
MIN_ADVANCE_M = 0.00035
RANGE_WEIGHT = 4.0
JOINT_DAMPING = 0.015


class NearbyGoal:
    """Qualify arrival using distinct camera frames; all distances are metres."""

    def __init__(self):
        self.arrived = False
        self.since = None
        self.last = -math.inf
        self.phase = "waiting_stable_range"

    def missing(self):
        self.since = None
        self.phase = "waiting_stable_range"

    def observe(self, stamp, distance, raw, error_px, standoff):
        if stamp <= self.last:
            return
        if stamp - self.last > 0.15:
            self.since = None
        self.last = stamp
        # Compare in mm, avoiding floating point ambiguity at the band edges.
        low = round((min(raw, distance) - standoff) * 1000, 6)
        high = round((max(raw, distance) - standoff) * 1000, 6)
        if low < 1000 * NEARBY_MIN_CLEARANCE_M:
            self.phase = "inside_standoff"
        elif low > (70 if self.arrived else 50):
            self.arrived = False
            self.phase = "advance"
        elif high > (70 if self.arrived else 50):
            self.phase = "waiting_stable_range"
        elif error_px > (12 if self.arrived else 9):
            self.phase = "aim_only"
        elif self.arrived:
            self.phase = "nearby"
        else:
            if self.since is None:
                self.since = stamp
            self.arrived = stamp - self.since >= 0.5
            self.phase = "nearby" if self.arrived else "confirming_nearby"
        if self.phase != "confirming_nearby":
            self.since = None


@dataclass(frozen=True)
class AimStep:
    start: np.ndarray
    goal: np.ndarray
    error: np.ndarray
    jacobian: np.ndarray
    roll: float | None = None


@dataclass(frozen=True)
class ApproachStep:
    start: np.ndarray
    goal: np.ndarray
    error: np.ndarray
    distance: float
    travel: float
    jacobian: np.ndarray | None = None
    aligning: bool = False


class ApproachProgress:
    def __init__(self):
        self.reference = None
        self.travel = 0.0
        self.blocked = False

    def sent(self, step):
        if self.reference is None:
            self.reference = step.distance
        self.travel += step.travel

    @property
    def remaining(self):
        return MAX_UNVERIFIED_TRAVEL_M - self.travel

    def check(self, measured):
        if self.reference is not None:
            improvement = self.reference - measured
            if improvement >= 0.006:
                self.reference = measured
                self.travel = 0.0
            elif improvement < -0.018 or self.remaining < MIN_ADVANCE_M:
                self.blocked = True
        return not self.blocked


def feature_jacobian(optical, jacobian):
    depth = optical[2]
    bearing = (jacobian[:2] - np.outer(optical[:2] / depth, jacobian[2])) / depth
    return np.vstack((bearing, optical @ jacobian / np.linalg.norm(optical)))


def solve_bounded(matrix, desired, low, high):
    """Solve the damped least-squares problem on the actual joint interval."""
    # The positive damping makes every free-joint subsystem positive definite,
    # including at a singular pose. Fixed joints stay in the residual.
    hessian = matrix.T @ matrix + JOINT_DAMPING * np.eye(len(low))
    rhs = matrix.T @ desired
    delta = np.clip(np.zeros(len(low)), low, high)
    fixed = low == high
    free = ~fixed
    for _ in range(8 * len(low)):
        if np.any(free):
            reduced_rhs = rhs[free] - hessian[np.ix_(free, ~free)] @ delta[~free]
            optimum = np.linalg.solve(hessian[np.ix_(free, free)], reduced_rhs)
            indices = np.flatnonzero(free)
            direction = optimum - delta[free]
            below, above = optimum < low[free], optimum > high[free]
            if np.any(below | above):
                ratios = np.full(len(indices), np.inf)
                ratios[below] = (low[free][below] - delta[free][below]) / direction[below]
                ratios[above] = (high[free][above] - delta[free][above]) / direction[above]
                first = np.argmin(ratios)
                delta[free] += np.clip(ratios[first], 0, 1) * direction
                idx = indices[first]
                delta[idx] = low[idx] if below[first] else high[idx]
                free[idx] = False
                continue
            delta[free] = optimum
        gradient = hessian @ delta - rhs
        violation = np.where(delta == low, -gradient, gradient)
        violation[free | fixed] = 0
        idx = np.argmax(violation)
        if violation[idx] <= 1e-10:
            break
        free[idx] = True
    return np.clip(delta, low, high)


ROLL_TOLERANCE = math.radians(3)


def edge_roll(corners):
    """Signed inclination of the decoded Tag x edge, treating a line modulo pi."""
    points = np.asarray(corners, dtype=float)
    if points.shape != (4, 2) or not np.all(np.isfinite(points)):
        return None
    edge = points[1] - points[0] + points[2] - points[3]
    if np.linalg.norm(edge) < 12:
        return None
    return (math.atan2(edge[1], edge[0]) + math.pi / 2) % math.pi - math.pi / 2


def roll_task(matrix, desired, roll):
    if roll is None:
        return matrix, desired
    angle, axis = roll
    return np.vstack((matrix, axis)), np.r_[desired, np.clip(angle * .45, -.035, .035)]


def aim_step(joints, lower, upper, bearing, camera_jacobian, error, focal, profile, roll=None):
    """Align the optical axis and the measured Tag edge in the same joint solve."""
    low, high = lower - joints, upper - joints
    error_size = np.linalg.norm(error)
    if (error_size == 0 and roll is None) or np.any(low > 0) or np.any(high < 0):
        return None
    if profile >= 3:
        axis = profile - 3
        low[axis] = high[axis] = 0.0
    scale = 0.5 ** profile if profile < 3 else 1.0
    desired = -error / focal * min(0.55, 0.03 * focal / max(error_size, 1e-9)) * scale
    matrix = np.vstack((bearing, 1.1 * camera_jacobian))
    matrix, target = roll_task(matrix, np.r_[desired, np.zeros(3)], roll)
    delta = solve_bounded(matrix, target, low * scale, high * scale)
    translation = np.linalg.norm(camera_jacobian @ delta)
    if translation > 0.0015:
        delta *= 0.0015 / translation
    predicted = error + focal * (bearing @ delta)
    improves_roll = (roll is not None and abs(roll[0]) > ROLL_TOLERANCE
                     and abs(roll[0]) - abs(roll[0] - roll[1] @ delta) > math.radians(.07)
                     and np.linalg.norm(predicted) <= max(8., error_size + 1.))
    if (error_size - np.linalg.norm(predicted) < 0.18 and not improves_roll) or np.max(np.abs(delta)) < 0.00025:
        return None
    return AimStep(joints, joints + delta, error, bearing, None if roll is None else roll[0])


def approach_image_ok(error, predicted, focal, aligning):
    if aligning:
        before = np.linalg.norm(error)
        return before <= focal * COMBINED_BEARING_LIMIT and before - np.linalg.norm(predicted) >= 0.18
    return (np.max(np.abs(error)) <= ALIGNMENT_PX and np.max(np.abs(predicted)) <= ALIGNMENT_PX
            and np.linalg.norm(predicted) <= np.linalg.norm(error) + 2.5)


def approach_step(joints, lower, upper, distance, jacobian, camera_jacobian, error, focal, standoff, profile,
                  budget=MAX_UNVERIFIED_TRAVEL_M, *, aligning=False, speed_scale=1.0, roll=None):
    """Solve image bearings and inward range motion together, with joint bounds."""
    if distance <= standoff + STOP_MARGIN_M or np.any(lower > upper):
        return None
    low = (lower - joints).copy()
    high = (upper - joints).copy()
    if profile >= 3:
        index = profile - 3
        if not low[index] <= 0 <= high[index]:
            return None
        low[index] = high[index] = 0.0
    scale = 0.5 ** min(profile, 2) if profile < 3 else 1.0
    bearing, range_row = jacobian[:2], jacobian[2]
    range_weight = RANGE_WEIGHT * (0.6 if aligning else 1.0)
    matrix = np.vstack((bearing, range_weight * range_row))
    # Use a larger Cartesian stride only when there is room to slow down.
    clearance = distance - standoff - STOP_MARGIN_M
    stride_scale = min(np.clip(speed_scale, 1.0, 2.0), 1.0 + max(0.0, clearance - 0.05) / 0.10)
    max_step = MAX_CAMERA_STEP_M * stride_scale * (0.5 if aligning else 1.0)
    motion_limit = min(max_step, budget, distance - standoff - STOP_MARGIN_M)
    if motion_limit < MIN_ADVANCE_M:
        return None
    advance = motion_limit * scale
    bearing_step = 0.012 if aligning else 0.006
    desired = np.r_[np.clip(-0.35 * error / focal, -bearing_step, bearing_step), -range_weight * advance]
    max_inward = min(advance + 0.001, motion_limit)
    if np.sum(np.maximum(-range_row * low, -range_row * high)) < MIN_ADVANCE_M:
        return None
    # When bearing dominates the first solution, recover range authority before
    # giving up on this joint configuration. Every trial uses the same limits.
    for radial_gain in (1.0, 2.0, 4.0):
        matrix[-1] = radial_gain * range_weight * range_row
        desired[-1] = -radial_gain * range_weight * advance
        task, target = roll_task(matrix, desired, roll)
        delta = solve_bounded(task, target, low, high)
        travel = float(np.linalg.norm(camera_jacobian @ delta))
        inward = -float(range_row @ delta)
        if inward < MIN_ADVANCE_M:
            continue
        scale = min(1.0, motion_limit / max(travel, 1e-12), max_inward / inward)
        delta *= scale
        travel *= scale
        inward *= scale
        next_error = error + focal * (bearing @ delta)
        goal = joints + delta
        if (inward >= MIN_ADVANCE_M and approach_image_ok(error, next_error, focal, aligning)
                and np.all(goal >= lower - 1e-10) and np.all(goal <= upper + 1e-10)):
            return ApproachStep(joints, goal, error, distance, max(travel, inward), jacobian, aligning)
    return None
