"""Display-only joint torque filtering and stationary no-load baselines.

This module never commands either arm. Baselines last for the current
connection only and describe the pose in which they were recorded; they are
not a gravity-compensated external-force estimate.
"""

from __future__ import annotations

import math
from typing import Any, Iterable


class TorqueMonitor:
    def __init__(
        self,
        joints: Iterable[str],
        alpha: float = 0.2,
        baseline_duration: float = 3.0,
        max_baseline_drift_deg: float = 2.0,
    ) -> None:
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha must be in (0, 1]")
        if baseline_duration <= 0.0:
            raise ValueError("baseline_duration must be positive")
        self.joints = tuple(joints)
        self.alpha = float(alpha)
        self.baseline_duration = float(baseline_duration)
        self.max_baseline_drift_deg = float(max_baseline_drift_deg)
        self.last_error = ""
        self._raw: dict[str, float] = {}
        self._filtered: dict[str, float] = {}
        self._baseline: dict[str, float] = {}
        self._samples: dict[str, list[float]] = {}
        self._collecting = False
        self._started_at: float | None = None
        self._start_positions: dict[str, float] = {}

    @property
    def collecting(self) -> bool:
        return self._collecting

    @property
    def has_baseline(self) -> bool:
        return len(self._baseline) == len(self.joints)

    @staticmethod
    def _finite(value: Any) -> float | None:
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        return number if math.isfinite(number) else None

    def start_baseline(self) -> None:
        self.last_error = ""
        self._samples = {joint: [] for joint in self.joints}
        self._start_positions = {}
        self._started_at = None
        self._collecting = True

    def cancel_baseline(self) -> None:
        self._collecting = False
        self._started_at = None
        self._samples = {}
        self._start_positions = {}

    def clear_baseline(self) -> None:
        self.cancel_baseline()
        self._baseline = {}
        self.last_error = ""

    def reset_filter(self) -> None:
        """Discard stale torque history without discarding the no-load baseline."""
        self._raw = {}
        self._filtered = {}

    def reset(self) -> None:
        self.clear_baseline()
        self.reset_filter()

    def update(self, observation: dict[str, Any], now: float) -> str | None:
        """Update display values; return completed/error when sampling ends."""
        self._raw = {}
        if self._collecting and self._started_at is None:
            self._started_at = now

        for joint in self.joints:
            torque = self._finite(observation.get(f"{joint}.torque"))
            if torque is None:
                self._filtered.pop(joint, None)
            else:
                self._raw[joint] = torque
                previous = self._filtered.get(joint, torque)
                self._filtered[joint] = previous + self.alpha * (torque - previous)
                if self._collecting:
                    self._samples[joint].append(torque)

            position = self._finite(observation.get(f"{joint}.pos"))
            if self._collecting and position is not None:
                start_position = self._start_positions.setdefault(joint, position)
                if abs(position - start_position) > self.max_baseline_drift_deg:
                    self.last_error = "记录期间检测到姿态变化，请保持 Follower 静止后重试。"
                    self.cancel_baseline()
                    return "error"

        if not self._collecting or self._started_at is None:
            return None
        if now - self._started_at < self.baseline_duration:
            return None

        if all(self._samples.get(joint) for joint in self.joints):
            self._baseline = {
                joint: math.fsum(self._samples[joint]) / len(self._samples[joint])
                for joint in self.joints
            }
            self.cancel_baseline()
            self.last_error = ""
            return "completed"

        self.last_error = "力矩反馈不完整，本次基线记录已取消。"
        self.cancel_baseline()
        return "error"

    def snapshot(self, now: float) -> dict[str, Any]:
        progress = 0.0
        if self._collecting and self._started_at is not None:
            progress = min(1.0, max(0.0, (now - self._started_at) / self.baseline_duration))
        load = {
            joint: self._filtered[joint] - self._baseline[joint]
            for joint in self.joints
            if joint in self._filtered and joint in self._baseline
        }
        return {
            "raw": dict(self._raw),
            "filtered": dict(self._filtered),
            "baseline": dict(self._baseline),
            "load": load,
            "available": self.has_baseline,
            "collecting": self._collecting,
            "progress": progress,
            "duration": self.baseline_duration,
            "error": self.last_error,
        }
