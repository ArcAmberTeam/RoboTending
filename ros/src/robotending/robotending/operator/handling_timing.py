"""Accelerate along the exact checked joint path, without moving its knots."""

import math

import numpy as np


def smooth_path(points, intervals, acceleration):
    """Limit path speed locally, including turns and the driver's 20 Hz clock.

    Scalar progress preserves each collision-checked joint segment. Forward and
    backward passes reserve braking distance for every bend and the endpoint.
    Collinear interpolation knots do not cause repeated stops. Joint-direction
    changes share the acceleration budget with the scalar speed ramps.
    """
    points = np.asarray(points)
    intervals = np.asarray(intervals)
    slopes = np.diff(points, axis=0)/intervals[:, None]
    ramps = acceleration*.4/np.max(np.abs(slopes), axis=1)
    rates = np.ones(len(points))
    rates[0] = rates[-1] = 0.
    for i in range(1, len(points)-1):
        jump = float(np.max(np.abs(slopes[i]-slopes[i-1])))
        if jump > 1e-12:
            rates[i] = min(1., acceleration*.2*.05/jump)
    for i, (distance, ramp) in enumerate(zip(intervals, ramps)):
        rates[i+1] = min(rates[i+1], math.sqrt(rates[i]**2+2*ramp*distance))
    for i in range(len(intervals)-1, -1, -1):
        rates[i] = min(rates[i], math.sqrt(rates[i+1]**2+2*ramps[i]*intervals[i]))
    samples = [(0., points[0])]
    elapsed = 0.
    for i, (distance, ramp) in enumerate(zip(intervals, ramps)):
        begin, end = rates[i:i+2]
        peak = min(1., math.sqrt(ramp*distance+(begin**2+end**2)/2))
        up = max(0., (peak**2-begin**2)/(2*ramp))
        down = max(0., (peak**2-end**2)/(2*ramp))
        cruise = max(0., distance-up-down)
        t_up, t_flat, t_down = (peak-begin)/ramp, cruise/peak, (peak-end)/ramp
        duration = t_up+t_flat+t_down
        times = np.linspace(0., duration, max(2, math.ceil(duration/.05)+1))[1:].tolist()
        times += [at for at in (t_up, t_up+t_flat) if 0 < at < duration]
        for at in sorted(set(times)):
            if at <= t_up:
                progress = begin*at+ramp*at**2/2
            elif at <= t_up+t_flat:
                progress = up+peak*(at-t_up)
            else:
                left = duration-at
                progress = distance-end*left-ramp*left**2/2
            q = points[i]+np.clip(progress/distance,0.,1.)*(points[i+1]-points[i])
            if at >= duration: q = points[i+1].copy()
            samples.append((elapsed+at,q))
        elapsed += duration
    compact = [samples[0]]
    for at, q in samples[1:]:
        if at-compact[-1][0] < 1e-6:
            compact[-1] = (at, q)
        else: compact.append((at,q))
    times = np.array([at for at,_ in compact])
    values = np.array([q for _,q in compact])
    dt = np.diff(times)
    velocity = np.diff(values,axis=0)/dt[:,None]
    changes = np.diff(np.vstack((np.zeros((1,values.shape[1])),velocity,np.zeros((1,values.shape[1])))),axis=0)
    spans = np.r_[dt[0]/2,(dt[:-1]+dt[1:])/2,dt[-1]/2]
    scale = max(1., math.sqrt(float(np.max(np.abs(changes)/spans[:,None]))/acceleration))
    # Linear interpolation has slope jumps at knots. Bound the total absolute
    # speed change in any 50 ms window, not just its average over a long segment.
    prefix = np.vstack((np.zeros((1,changes.shape[1])),np.cumsum(np.abs(changes),axis=0)))
    ends = np.searchsorted(times*scale,times*scale+.05,side="right")
    jump = float(np.max(prefix[ends]-prefix[np.arange(len(times))]))/scale
    scale *= max(1.,jump/(acceleration*.05))*1.000001
    return [(float(at*scale),q) for at,q in compact]
