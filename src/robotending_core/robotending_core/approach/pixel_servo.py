"""Bounded image-plane servo using measured joint and pixel displacement."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ImageStep:
    start: np.ndarray
    goal: np.ndarray
    error: np.ndarray
    axis: int
    direction: int
    restoring: bool = False


class PixelServo:
    def __init__(self, center_tolerance=7.0):
        self.center_tolerance = center_tolerance
        self.columns = {}
        self.blocked = set()
        self.block_reference = None
        self.restore = None
        self.centered = False
        self.suspended = False

    def lost(self):
        self.restore = None
        self.blocked.clear()
        self.block_reference = None
        self.centered = False
        self.suspended = False

    def reject(self, step):
        self.blocked.add((step.axis, step.direction))
        self.block_reference = step.start, step.error
        if step.restoring:
            self.restore = None
            self.suspended = True

    def propose(self, joints, error, lower, upper, step_limit, stable):
        if self.block_reference is not None:
            pose, image = self.block_reference
            if np.max(np.abs(joints - pose)) > 0.025 or np.linalg.norm(image - error) > 8.0:
                self.blocked.clear()
                self.block_reference = None
                self.suspended = False
        if self.suspended:
            return None
        if self.restore is not None:
            rejected = self.restore
            self.restore = None
            # A moved target invalidates the comparison that requested this return.
            if stable and np.linalg.norm(error - rejected.error) < 9.0:
                goal = joints.copy()
                i = rejected.axis
                goal[i] = np.clip(rejected.start[i], max(lower[i], joints[i] - step_limit),
                                  min(upper[i], joints[i] + step_limit))
                if np.all(goal >= lower) and np.all(goal <= upper) and abs(goal[i] - joints[i]) > 0.001:
                    return ImageStep(joints, goal, error, i, -rejected.direction, restoring=True)

        # Hysteresis keeps the arm quiet when pixel rounding crosses the deadband.
        threshold = self.center_tolerance + (3.0 if self.centered else 0.0)
        self.centered = np.linalg.norm(error, ord=np.inf) <= threshold
        if self.centered or np.any(joints < lower) or np.any(joints > upper):
            return None
        # Wrist axes match the original controller. They only determine which
        # unmeasured direction to try first, never the measured response.
        priors = {4: np.array([-520.0, 0.0]), 3: np.array([0.0, -520.0])}
        order = (4, 3, 0, 1, 2, 5)
        rank = []
        for preference, i in enumerate(order):
            column = self.columns.get(i)
            if column is None and not stable:
                continue
            for direction in (-1, 1):
                if (i, direction) in self.blocked:
                    continue
                amount = np.clip(direction * step_limit, lower[i] - joints[i], upper[i] - joints[i])
                if abs(amount) < 0.0015:
                    continue
                gain = 0.0
                if column is not None:
                    gain = float(np.linalg.norm(error) - np.linalg.norm(error + column * amount))
                    if gain <= 0.18:
                        continue
                elif i in priors:
                    gain = float(np.linalg.norm(error) - np.linalg.norm(error + priors[i] * amount))
                rank.append((column is not None, gain, -preference, i, direction, amount))
        if not rank:
            return None
        _, _, _, axis, direction, amount = max(rank)
        goal = joints.copy()
        goal[axis] += amount
        return ImageStep(joints, goal, error, axis, direction)

    def observe(self, step, joints, error, stable):
        if step.restoring:
            if np.max(np.abs(joints - step.goal)) > 0.0015:
                self.reject(step)
            return
        travel = joints - step.start
        moved = travel[step.axis]
        if moved * step.direction < 0.0008:
            self.reject(step)
            return
        delta = error - step.error
        if not stable or np.linalg.norm(delta) > 9.0:
            # A moving tag is still trackable with known columns, but is not
            # evidence of a joint's direction.
            return
        gain = np.linalg.norm(step.error) - np.linalg.norm(error)
        if np.linalg.norm(delta) >= 0.25 and np.linalg.norm(np.delete(travel, step.axis), ord=np.inf) < 0.0015:
            measured = delta / moved
            old = self.columns.get(step.axis)
            if old is None or np.dot(old, measured) <= 0:
                self.columns[step.axis] = measured
            else:
                self.columns[step.axis] = 0.65 * old + 0.35 * measured
        if gain < 0.18:
            self.reject(step)
            if gain < -0.45:
                self.restore = step
