"""Filter short vision and encoder windows without extending their freshness."""

import math

import numpy as np


PIXEL_INLIER_PX = 2.5
MAX_IMAGE_SPEED_PX_S = 180.0
RANGE_INLIER_M = 0.009
JOINT_ARRIVAL_RAD = math.radians(0.12)
JOINT_STILL_RAD = math.radians(0.06)
STEP_FEEDBACK_TIMEOUT_S = 1.55


def recent_values(samples, after, count):
    return np.asarray([value for stamp, value in samples if stamp >= after][-count:])


def inliers(residuals, tolerance):
    mask = residuals <= tolerance
    return mask if np.count_nonzero(mask) >= 3 and np.count_nonzero(mask[-3:]) >= 2 else None


def filtered_pixels(samples, after):
    window = [(stamp, point) for stamp, point in samples if stamp >= after][-5:]
    points = np.asarray([point for _, point in window])
    if len(points) < 3:
        return None
    center = np.median(points, axis=0)
    mask = inliers(np.linalg.norm(points - center, axis=1), PIXEL_INLIER_PX)
    if len(window) >= 4 and (mask is None or not mask[-1]):
        times = np.asarray([stamp for stamp, _ in window])
        moving = moving_pixels(times - times[-1], points)
        if moving is not None:
            return moving, True
    return (center, False) if mask is None else (np.median(points[mask], axis=0), True)


def moving_pixels(times, points):
    # Use the median pairwise slope; an isolated false corner has little leverage.
    if -times[0] > 0.20:
        return None
    earlier, later = np.nonzero((times[None, :] - times[:, None]) >= 0.018)
    if len(earlier) < 5:
        return None
    slopes = (points[later] - points[earlier]) / (times[later] - times[earlier])[:, None]
    velocity = np.median(slopes, axis=0)
    if np.linalg.norm(velocity) > MAX_IMAGE_SPEED_PX_S:
        return None
    offsets = points - times[:, None] * velocity
    center = np.median(offsets, axis=0)
    consistent = np.linalg.norm(offsets - center, axis=1) <= PIXEL_INLIER_PX
    if consistent[-1] and np.count_nonzero(consistent) >= 4:
        return np.median(offsets[consistent], axis=0)
    return None


def filtered_range(samples, after):
    points = recent_values(samples, after, 5)
    if len(points) < 3:
        return None
    ranges = np.linalg.norm(points, axis=1)
    mask = inliers(np.abs(ranges - np.median(ranges)), RANGE_INLIER_M)
    return None if mask is None else np.median(points[mask], axis=0)


def joint_arrival(samples, after, start, goal, current, step_limit, allow_partial):
    """Return whether feedback has settled and whether to hold the measured pose."""
    joints = recent_values(samples, after, 3)
    if len(joints) < 3 or np.max(np.ptp(joints, axis=0)) > JOINT_STILL_RAD:
        return False, False
    remaining = np.max(np.abs(current - goal))
    settled_error = max(remaining, np.max(np.abs(np.median(joints, axis=0) - goal)))
    if settled_error <= JOINT_ARRIVAL_RAD:
        return True, False
    requested = goal - start
    progress = float(np.dot(current - start, requested))
    partial = allow_partial and remaining <= step_limit and progress >= 0.5 * float(requested @ requested)
    return partial, partial
