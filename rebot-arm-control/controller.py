"""Threaded hardware controller for the reBot desktop console.

All hardware objects are owned by the worker thread. The Tk UI only exchanges
messages through queues, so control and telemetry never run on the UI thread.
"""

from __future__ import annotations

import logging
import math
import queue
import threading
import time
from collections import deque
from dataclasses import replace
from typing import Any, Callable

from tag_families import TAG_FAMILY_MAX_IDS
from torque_monitor import TorqueMonitor
from visual_servo import (
    CENTER_AXIS_MODES, CENTER_CONTROL_HZ, CENTER_WRIST_JOINTS, MAX_APPROACH_SPEED_DEG_S,
    MIN_APPROACH_TARGET_MM,
    ServoConfig, ServoStep, TagMeasurement, compute_servo_step,
)


LOGGER = logging.getLogger("rebot.console.controller")
JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_yaw",
    "wrist_roll",
    "gripper",
)
CONTROL_MODES = {"standard", "equal", "direct"}
# Equal/direct modes bypass the console's per-frame clamps. Their independent
# drive cap stays below the DM4340P rated 216°/s; hardware and temperature
# protections remain unchanged.
MIN_DRIVE_SPEED = 30.0
MAX_DRIVE_SPEED = 210.0
DEFAULT_DRIVE_SPEED = 150.0
DEFAULT_FILTER_ALPHA = 0.35
MIN_TORQUE_LIMIT_NM = 1.0
MAX_TORQUE_LIMIT_NM = 20.0
TORQUE_LIMIT_NM = 12.0
VISION_TIMEOUT_S = 0.65
MIN_CENTER_SPEED = 2.0
MAX_CENTER_SPEED = 20.0
DEFAULT_CENTER_SPEED = 3.0
JOINT_ROUNDING_DEG = 1e-6


class PoseSyncUnavailable(ValueError):
    """The current image cannot be paired with recent joint feedback."""


class ArmController:
    """Serializes device lifecycle, teleoperation, homing, and calibration."""

    def __init__(
        self,
        events: queue.Queue,
        pair_factory: Callable[..., tuple[Any, Any]] | None = None,
        calibration_factory: Callable[..., Any] | None = None,
    ) -> None:
        self.events = events
        self.commands: queue.Queue = queue.Queue()
        self.pair_factory = pair_factory or self._default_pair_factory
        self.calibration_factory = calibration_factory or self._default_calibration_factory

        self.state = "disconnected"
        self.params = {
            "speed": 15.0,
            "fps": 50.0,
            "max_relative": 1.0,
            "control_mode": "standard",
            "filter_alpha": DEFAULT_FILTER_ALPHA,
            "drive_speed": DEFAULT_DRIVE_SPEED,
            "torque_limit": TORQUE_LIMIT_NM,
        }
        self.ports = {"leader": "/dev/ttyUSB0", "follower": "/dev/ttyACM0"}
        self.leader: Any = None
        self.robot: Any = None
        self.teleoping = False
        self.auto_tracking = False
        self.auto_config: ServoConfig | None = None
        self.auto_measurement: TagMeasurement | None = None
        self.auto_tag_id: int | None = None
        self.auto_tag_family: str | None = None
        self.auto_last_processed_frame: float | None = None
        self.auto_wait_started_at: float | None = None
        self.auto_wait_phase: str | None = None
        self.auto_request_id = ""
        self.auto_origin: dict[str, float] | None = None
        self.auto_started_at = 0.0
        self.auto_last_status_at = 0.0
        self.auto_last_status_phase = None
        self.auto_solver_ms = 0.0
        self.auto_vision_age_ms: float | None = None
        self.last_observation: dict[str, Any] | None = None
        self._pose_history = deque(maxlen=128)
        self._whole_arm_servo: Any = None
        self._tag_center_ik: Any = None
        self.shutdown_requested = False

        self.calibration_device: Any = None
        self.calibration_kind: str | None = None
        self.thread = threading.Thread(target=self.run, name="rebot-hardware", daemon=True)
        self._last_telemetry = 0.0
        self._last_tick: float | None = None
        self._equal_filter: dict[str, float] = {}
        self.torque_monitor = TorqueMonitor(JOINTS)
        self.overload_info: dict[str, Any] | None = None

    def start(self) -> None:
        self.thread.start()

    def send(self, command: str, **payload: Any) -> None:
        self.commands.put((command, payload))

    def _emit(self, event_type: str, **payload: Any) -> None:
        self.events.put({"type": event_type, **payload})

    def _log(self, message: str, level: str = "INFO") -> None:
        self._emit("log", level=level, message=message)

    def _set_state(self, state: str, message: str = "") -> None:
        self.state = state
        self._emit("state", state=state, message=message)

    @staticmethod
    def _robot_config(ports: dict[str, str], params: dict[str, float]):
        from lerobot_robot_seeed_b601.config_seeed_b601_dm_follower import (
            SeeedB601DMFollowerConfig,
        )

        return SeeedB601DMFollowerConfig(
            port=ports["follower"],
            id="follower1",
            can_adapter="damiao",
            pos_vel_velocity=float(params["speed"]),
            max_relative_target=float(params["max_relative"]),
        )

    @staticmethod
    def _leader_config(ports: dict[str, str]):
        from lerobot_teleoperator_rebot_arm_102.config_rebot_arm_102_leader import (
            RebotArm102LeaderConfig,
        )

        return RebotArm102LeaderConfig(
            port=ports["leader"],
            id="rebot_arm_102_leader",
        )

    def _default_pair_factory(self, ports: dict[str, str], params: dict[str, float]):
        from lerobot_robot_seeed_b601.seeed_b601_dm_follower import SeeedB601DMFollower
        from lerobot_teleoperator_rebot_arm_102.rebot_arm_102_leader import RebotArm102Leader

        robot = SeeedB601DMFollower(self._robot_config(ports, params))
        leader = RebotArm102Leader(self._leader_config(ports))
        return leader, robot

    def _default_calibration_factory(
        self, kind: str, ports: dict[str, str], params: dict[str, float]
    ):
        if kind == "follower":
            from lerobot_robot_seeed_b601.seeed_b601_dm_follower import SeeedB601DMFollower

            return SeeedB601DMFollower(self._robot_config(ports, params))
        if kind == "leader":
            from lerobot_teleoperator_rebot_arm_102.rebot_arm_102_leader import RebotArm102Leader

            return RebotArm102Leader(self._leader_config(ports))
        raise ValueError(f"Unknown calibration device: {kind}")

    def run(self) -> None:
        self._log("后台控制线程已启动；尚未连接机械臂。")
        while not self.shutdown_requested:
            try:
                active = self.teleoping or self.auto_tracking or (
                    self.state in {"connected", "overload", "auto_track"}
                    and self.robot
                    and self.leader
                )
                if active:
                    self._drain_commands()
                    if self.shutdown_requested:
                        break
                    active = self.teleoping or self.auto_tracking or (
                        self.state in {"connected", "overload", "auto_track"}
                        and self.robot
                        and self.leader
                    )
                    if active:
                        started = time.perf_counter()
                        self._tick(send_action=self.teleoping or self.auto_tracking)
                        self._wait_for_next_tick(started)
                    continue

                timeout = 0.2 if self.state != "calibrating" else 0.1
                try:
                    command, payload = self.commands.get(timeout=timeout)
                except queue.Empty:
                    continue
                self._handle_command(command, payload)
            except Exception as exc:  # Hardware failures must disable, not repeatedly send.
                self._handle_failure(exc)

        self._log("后台控制线程已退出。")

    def _drain_commands(self) -> None:
        while True:
            try:
                command, payload = self.commands.get_nowait()
            except queue.Empty:
                return
            self._handle_command(command, payload)
            if self.shutdown_requested:
                return

    def _wait_for_next_tick(self, started: float) -> None:
        fps = CENTER_CONTROL_HZ if self.auto_tracking else float(self.params["fps"]) if self.teleoping else 10.0
        period = 1.0 / max(1.0, fps)
        remaining = max(0.0, period - (time.perf_counter() - started))
        try:
            command, payload = self.commands.get(timeout=remaining)
        except queue.Empty:
            return
        self._handle_command(command, payload)

    def _filter_equal_action(self, action: dict[str, Any]) -> dict[str, Any]:
        """Copy position targets with a first-order low-pass filter only."""
        alpha = float(self.params["filter_alpha"])
        filtered = dict(action)
        latest: dict[str, float] = {}
        for key, value in action.items():
            if not key.endswith(".pos"):
                continue
            target = float(value)
            if not math.isfinite(target):
                raise ValueError(f"Leader 目标包含非有限数值：{key}")
            previous = self._equal_filter.get(key, target)
            latest[key] = previous + alpha * (target - previous)
            filtered[key] = latest[key]
        self._equal_filter = latest
        return filtered

    def _observation_to_action(self, observation: dict[str, Any]) -> dict[str, float]:
        """Convert raw motor feedback to a complete hold/action frame."""
        if not self.robot:
            raise RuntimeError("Follower 尚未连接")
        directions = getattr(self.robot.config, "joint_directions", {})
        action = {}
        for name in JOINTS:
            raw_position = float(observation[f"{name}.pos"])
            direction = float(directions.get(name, 1.0))
            if not math.isfinite(raw_position) or not math.isfinite(direction) or direction == 0.0:
                raise ValueError(f"无法确认 {name} 的位置或方向映射")
            action[f"{name}.pos"] = raw_position / direction
        return action

    def _restore_drive_config(self) -> None:
        if self.robot is None:
            return
        direct_drive = self.params["control_mode"] in {"equal", "direct"}
        self.robot.config.pos_vel_velocity = (
            self.params["drive_speed"] if direct_drive else self.params["speed"]
        )
        self.robot.config.max_relative_target = (
            None if direct_drive else self.params["max_relative"]
        )

    def _clear_auto_state(self, restore: bool = True) -> None:
        self.auto_tracking = False
        self.auto_config = None
        self.auto_tag_id = None
        self.auto_tag_family = None
        self.auto_last_processed_frame = None
        self.auto_wait_started_at = None
        self.auto_wait_phase = None
        self._tag_center_ik = None
        self.auto_request_id = ""
        self.auto_origin = None
        self.auto_started_at = 0.0
        self.auto_last_status_at = 0.0
        self.auto_solver_ms = 0.0
        self.auto_vision_age_ms = None
        if restore:
            self._restore_drive_config()

    def _emit_auto_status(
        self, phase: str, message: str, step: ServoStep | None = None,
    ) -> None:
        self.auto_last_status_phase = phase
        measurement = self.auto_measurement if step is not None else None
        self._emit(
            "auto_status",
            phase=phase,
            message=message,
            request_id=self.auto_request_id,
            distance_mm=step.distance_mm if step is not None else None,
            error_x=step.error_x if step is not None else None,
            error_y=step.error_y if step is not None else None,
            deltas=dict(step.deltas) if step is not None else {},
            solver_ms=self.auto_solver_ms,
            vision_age_ms=self.auto_vision_age_ms,
            mode="tag",
            motion_direction=step.motion_direction if step is not None else None,
            motion_amount=step.motion_amount if step is not None else None,
            motion_vector_mm=step.motion_vector_mm if step is not None else None,
            measurement_timestamp=measurement.timestamp if measurement is not None else None,
            tag_id=measurement.tag_id if measurement is not None else None,
            tag_family=measurement.family if measurement is not None else None,
            target_distance_mm=(
                self.auto_config.target_distance_mm
                if self.auto_config is not None and self._tag_center_ik is not None
                and self._tag_center_ik.approach_enabled else None
            ),
        )

    def _stop_auto(
        self,
        message: str,
        observation: dict[str, Any] | None = None,
        phase: str = "stopped",
        step: ServoStep | None = None,
    ) -> None:
        """Stop visual servo at the measured pose; never auto-home on pause."""
        was_active = self.auto_tracking or self.state == "auto_track"
        if self.robot is not None and self.robot.is_connected:
            if observation is None:
                observation = self.robot.get_observation()
            if observation is not None:
                self.robot.send_action(self._observation_to_action(observation))
        # Publish the measurements that caused this stop before clearing state.
        if step is not None:
            step = replace(step, deltas={}, motion_direction=None, motion_amount=None, motion_vector_mm=None)
        self._emit_auto_status(phase, message, step)
        self._clear_auto_state()
        if was_active and self.state == "auto_track":
            self._set_state("connected", message)
        self._log(message, "WARNING" if phase in {"lost", "limit", "too_close", "error"} else "INFO")

    def _wait_for_center_data(
        self, phase: str, message: str, observation: dict[str, Any] | None = None,
        step: ServoStep | None = None,
    ) -> None:
        if phase in {"waiting_tag", "waiting_feedback"} and self._tag_center_ik.approach_enabled:
            self._tag_center_ik.discard_range_samples()
        if self.auto_wait_started_at is None:
            if observation is None:
                observation = self.robot.get_observation()
            self.robot.send_action(self._observation_to_action(observation))
            self.auto_wait_started_at = time.monotonic()
        if self.auto_wait_phase != phase:
            self.auto_wait_phase = phase
            self._emit_auto_status(phase, message, step)

    def _set_vision_target(self, raw: object) -> None:
        # A rejected replacement must not leave the previous target startable.
        self.auto_measurement = None
        if raw is None:
            return
        try:
            measurement = TagMeasurement.from_dict(raw)
            age = time.monotonic() - measurement.timestamp
            self.auto_vision_age_ms = age * 1000.0
            if age < -0.25:
                raise ValueError("视觉时间戳超前，已拒绝")
        except ValueError as exc:
            if self.auto_tracking and self.auto_config and self.auto_config.servo_mode == "center_ik":
                self._wait_for_center_data("waiting_tag", f"视觉数据无效，保持并等待新画面：{exc}")
            elif self.auto_tracking:
                self._stop_auto(f"视觉数据异常，已保持：{exc}", phase="error")
            else:
                self._log(f"忽略无效视觉目标：{exc}", "WARNING")
            return
        self.auto_measurement = measurement

    def _vision_is_fresh(self, measurement: Any) -> bool:
        age = time.monotonic() - measurement.timestamp
        self.auto_vision_age_ms = age * 1000.0
        return 0.0 <= age <= VISION_TIMEOUT_S

    def _remember_pose(self, observation: dict[str, Any]) -> None:
        self._pose_history.append((time.monotonic(), dict(observation)))

    def _pose_at(self, timestamp: float) -> dict[str, float]:
        """Interpolate feedback at the conservative camera read-start timestamp.

        No extrapolation across long feedback gaps. This is an approximation of
        exposure timing until the camera supplies sensor timestamps.
        """
        samples = list(self._pose_history)
        if not samples:
            raise PoseSyncUnavailable("尚无与图像同步的关节反馈")
        for (before, first), (after, second) in zip(samples, samples[1:]):
            if before <= timestamp <= after:
                if after - before > 0.2:
                    # An exact endpoint is still usable even after a feedback gap.
                    if timestamp == before:
                        return dict(first)
                    if timestamp == after:
                        return dict(second)
                    raise PoseSyncUnavailable("图像对应的关节反馈间隔过大")
                ratio = (timestamp - before) / max(after - before, 1e-12)
                return {f"{joint}.pos": float(first[f"{joint}.pos"]) * (1. - ratio)
                        + float(second[f"{joint}.pos"]) * ratio for joint in JOINTS}
        closest, observation = min(samples, key=lambda item: abs(item[0] - timestamp))
        if abs(closest - timestamp) > 0.1:
            raise PoseSyncUnavailable("没有足够接近图像时刻的关节反馈")
        return dict(observation)

    def _compute_auto_step(
        self,
        servo: ServoConfig,
        measurement: TagMeasurement,
        observation: dict[str, Any],
        reset_reference: bool = False,
    ) -> ServoStep:
        started = time.perf_counter()
        try:
            if servo.servo_mode == "joint":
                return compute_servo_step(servo, measurement)
            if servo.servo_mode == "center_ik":
                robot_config = self.robot.config
                return self._tag_center_ik.compute_step(
                    servo, measurement, observation, robot_config.joint_directions,
                    self._pose_at(measurement.timestamp),
                )
            if measurement.corners is None:
                raise ValueError("整臂吸引需要实时 AprilTag 四角数据，已拒绝运动")
            if self._whole_arm_servo is None:
                # Keep model loading out of ordinary teleoperation and device startup.
                from camera_calibration import load_camera_calibration
                from point_follow import WholeArmPointFollower

                calibration = load_camera_calibration(require_validated=True)
                self._whole_arm_servo = WholeArmPointFollower(calibration=calibration)
            if not self.robot:
                raise RuntimeError("Follower 尚未连接")
            directions = getattr(self.robot.config, "joint_directions", {})
            if reset_reference and hasattr(self._whole_arm_servo, "reset"):
                self._whole_arm_servo.reset(
                    observation,
                    joint_limits=getattr(self.robot.config, "joint_limits", {}),
                )
            if hasattr(self._whole_arm_servo, "set_measurement_pose"):
                self._remember_pose(observation)
                self._whole_arm_servo.set_measurement_pose(self._pose_at(measurement.timestamp))
            return self._whole_arm_servo.compute_step(
                servo, measurement, observation, directions
            )
        finally:
            self.auto_solver_ms = (time.perf_counter() - started) * 1000.0

    def _start_auto(self, payload: dict[str, Any]) -> None:
        if payload.get("developer") is not True:
            self._log("视觉跟随只能在开发者模式下启动。", "WARNING")
            self._emit_auto_status("blocked", "请先在界面开启开发者模式")
            return
        try:
            servo = ServoConfig.from_dict(payload.get("config", {}))
            tag_id = int(payload["tag_id"])
        except (KeyError, TypeError, ValueError) as exc:
            self._log(f"视觉跟随参数未应用：{exc}", "ERROR")
            self._emit_auto_status("blocked", f"参数无效：{exc}")
            return
        if (
            self.state != "connected"
            or self.teleoping
            or not self.robot
            or not self.leader
            or not self.robot.is_connected
            or not self.leader.is_connected
        ):
            self._log("视觉跟随启动失败：设备未处于已连接待机状态。", "WARNING")
            self._emit_auto_status("blocked", "设备未连接或遥操作仍在运行")
            return
        if self.torque_monitor.collecting:
            self._log("基线记录期间不能启动视觉跟随。", "WARNING")
            self._emit_auto_status("blocked", "请先完成或取消力矩基线记录")
            return
        center_mode = servo.servo_mode == "center_ik"
        family = payload.get("family") if center_mode else None
        measurement = self.auto_measurement
        if center_mode:
            if not isinstance(family, str) or not 0 <= tag_id <= TAG_FAMILY_MAX_IDS.get(family, -1):
                self._emit_auto_status("blocked", "目标标签家族或 ID 无效")
                return
        else:
            if measurement is None or measurement.tag_id != tag_id:
                self._emit_auto_status("blocked", f"没有实时目标 ID {tag_id}")
                return
            if not self._vision_is_fresh(measurement):
                self._emit_auto_status("blocked", "目标数据已过期，请确认识别画面实时更新")
                return

        step = None
        try:
            if center_mode:
                if payload.get("approach") is True:
                    from tag_whole_arm_ik import TagWholeArmIK

                    self._tag_center_ik = TagWholeArmIK(servo)
                else:
                    from tag_center_ik import TagCenterIK

                    self._tag_center_ik = TagCenterIK(payload["center_axes"])
            observation = self.robot.get_observation()
            hold_action = self._observation_to_action(observation)
            if center_mode:
                self._tag_center_ik.reset(observation, self.robot.config.joint_limits)
                self._remember_pose(observation)
            else:
                step = self._compute_auto_step(servo, measurement, observation, reset_reference=True)
        except Exception as exc:
            self._log(f"视觉跟随启动前检查失败，未发送运动：{exc}", "ERROR")
            self._emit_auto_status("blocked", f"启动前检查失败：{exc}")
            return
        if step is not None:
            if not self._vision_is_fresh(measurement):
                self._emit_auto_status("blocked", "启动前求解期间视觉数据已过期，请重新识别后启动")
                return
            if step.phase in {"complete", "too_close", "unreliable", "limit"}:
                self._emit_auto_status(step.phase, step.message, step)
                self._log(f"视觉跟随未启动：{step.message}", "WARNING")
                return

        self.auto_origin = hold_action
        self.auto_config = servo
        self.auto_tag_id = tag_id
        self.auto_tag_family = family
        self.auto_last_processed_frame = None
        self.auto_request_id = str(payload.get("command_id", ""))[:80]
        self.auto_started_at = time.monotonic()
        self.auto_wait_started_at = self.auto_started_at if center_mode else None
        self.auto_wait_phase = "waiting_tag" if center_mode else None
        self.auto_last_status_at = 0.0
        self.auto_tracking = True
        self.robot.config.pos_vel_velocity = servo.speed_deg_s
        self.robot.config.max_relative_target = max(0.2, servo.step_deg * 1.25)
        self._last_tick = None
        mode_text = "六关节整臂吸引" if servo.servo_mode == "whole_arm" else "三关节调试"
        if servo.servo_mode == "center_ik":
            mode_text = "AprilTag 整臂 IK 跟踪" if self._tag_center_ik.approach_enabled else "AprilTag 单轴对中"
        self._set_state(
            "auto_track",
            f"{mode_text}已启动：ID {tag_id}，单步≤{servo.step_deg:.2f}°，"
            f"速度≤{servo.speed_deg_s:.1f}°/s",
        )
        if center_mode:
            self._emit_auto_status("waiting_tag", f"IK 对中已启动，等待 {family} ID {tag_id} 的有效画面。")
        else:
            self._emit_auto_status(step.phase, step.message, step)

    def _auto_action(self, observation: dict[str, Any]) -> dict[str, float] | None:
        servo = self.auto_config
        measurement = self.auto_measurement
        if servo is None or self.auto_origin is None:
            self._stop_auto("视觉跟随状态异常，已保持当前姿态。", observation, phase="error")
            return None
        center_mode = servo.servo_mode == "center_ik"
        waiting_since = self.auto_wait_started_at
        now = time.monotonic()
        if not center_mode and now - self.auto_started_at >= servo.max_duration_s:
            self._stop_auto("已达到视觉跟随运行时限，保持当前姿态。", observation, phase="limit")
            return None
        if (
            measurement is None or measurement.tag_id != self.auto_tag_id
            or (center_mode and measurement.family != self.auto_tag_family)
        ):
            if center_mode:
                self._wait_for_center_data("waiting_tag", "未检测到指定 AprilTag，保持并等待。", observation)
            else:
                self._stop_auto("目标 AprilTag 丢失，已保持当前姿态。", observation, phase="lost")
            return None
        if not self._vision_is_fresh(measurement):
            if center_mode:
                self._wait_for_center_data("waiting_tag", "图像已过期，保持并等待新画面。", observation)
            else:
                self._stop_auto("视觉数据已过期，已保持当前姿态。", observation, phase="lost")
            return None
        if waiting_since is not None and measurement.timestamp <= waiting_since:
            return None
        if center_mode:
            if self.auto_last_processed_frame is not None and measurement.timestamp <= self.auto_last_processed_frame:
                return None
            self.auto_last_processed_frame = measurement.timestamp

        try:
            step = self._compute_auto_step(servo, measurement, observation)
        except PoseSyncUnavailable as exc:
            if center_mode:
                self._wait_for_center_data("waiting_feedback", f"{exc}，保持并等待下一帧。")
            else:
                self._stop_auto(f"视觉求解异常，已保持当前姿态：{exc}", phase="error")
            return None
        except Exception as exc:
            self._stop_auto(f"视觉求解异常，已保持当前姿态：{exc}", phase="error")
            return None
        # IK and feedback I/O can consume the remaining frame/runtime budget.
        # Re-read the pose when holding after a slow solve; the pre-solve pose
        # may no longer be the current position of the moving arm.
        now = time.monotonic()
        if not self._vision_is_fresh(measurement):
            if center_mode:
                self._wait_for_center_data("waiting_tag", "求解期间图像已过期，保持并等待新画面。")
            else:
                self._stop_auto("视觉求解期间数据已过期，已保持当前姿态。", phase="lost")
            return None
        if not center_mode and now - self.auto_started_at >= servo.max_duration_s:
            self._stop_auto("已达到视觉跟随运行时限，保持当前姿态。", phase="limit")
            return None
        if center_mode and step.phase in {"unreliable", "waiting_range"}:
            phase = "waiting_tag" if step.phase == "unreliable" else step.phase
            self._wait_for_center_data(phase, step.message, observation, step)
            return None
        if step.phase in {"complete", "too_close", "unreliable", "limit", "approach_blocked"}:
            self._stop_auto(step.message, observation, phase=step.phase, step=step)
            return None
        action = self._observation_to_action(observation)
        limits = getattr(self.robot.config, "joint_limits", {})
        directions = getattr(self.robot.config, "joint_directions", {})
        for joint, delta in step.deltas.items():
            key = f"{joint}.pos"
            target = action[key] + float(delta)
            direction = float(directions.get(joint, 1.0))
            travel_scale = direction if center_mode else 1.0
            travel_target = target * travel_scale
            travel_origin = self.auto_origin[key] * travel_scale
            rounding = JOINT_ROUNDING_DEG if center_mode else 0.0
            if abs(travel_target - travel_origin) > servo.max_travel_deg + rounding:
                self._stop_auto(
                    f"{joint} 超出跟踪行程限制 ±{servo.max_travel_deg:.1f}°，已保持。",
                    observation,
                    phase="limit",
                )
                return None
            if center_mode:
                travel_min = travel_origin - servo.max_travel_deg
                travel_max = travel_origin + servo.max_travel_deg
                target = min(travel_max, max(travel_min, travel_target)) / direction
            if joint in limits:
                lower, upper = sorted(float(value) for value in limits[joint])
                raw_target = target * direction
                if not lower - rounding <= raw_target <= upper + rounding:
                    self._stop_auto(f"{joint} 达到机械关节限位，已保持。", observation, phase="limit")
                    return None
                if center_mode:
                    target = min(upper, max(lower, raw_target)) / direction
            action[key] = target
        if waiting_since is not None:
            self.auto_wait_started_at = None
            self.auto_wait_phase = None
            self._emit_auto_status(step.phase, f"已收到有效跟踪数据。{step.message}", step)
            self.auto_last_status_at = now
        elif now - self.auto_last_status_at >= 0.1 or (
            center_mode and step.phase != self.auto_last_status_phase
        ):
            self.auto_last_status_at = now
            self._emit_auto_status(step.phase, step.message, step)
        return action

    def _tick(self, send_action: bool) -> None:
        if not self.robot or not self.leader:
            return
        tick_started = time.perf_counter()

        observe_started = time.perf_counter()
        observation = self.robot.get_observation()
        observation_monotonic = time.monotonic()
        self._remember_pose(observation)
        self.last_observation = observation
        observe_ms = (time.perf_counter() - observe_started) * 1000.0

        torque_sampled_at = time.perf_counter()
        baseline_event = self.torque_monitor.update(observation, torque_sampled_at)
        filtered_torque = self.torque_monitor.snapshot(torque_sampled_at)["filtered"]
        send_ms = 0.0
        overload = (
            self._find_overload(observation, filtered_torque)
            if self.state in {"connected", "teleop", "auto_track"}
            else None
        )
        if overload is not None:
            send_started = time.perf_counter()
            self._engage_overload_lock(observation, *overload)
            send_ms = (time.perf_counter() - send_started) * 1000.0
            send_action = False

        leader_started = time.perf_counter()
        action = self.leader.get_action()
        leader_ms = (time.perf_counter() - leader_started) * 1000.0
        command = None
        if send_action and self.auto_tracking:
            command = self._auto_action(observation)
            send_action = command is not None and self.auto_tracking
        else:
            command = (
                self._filter_equal_action(action)
                if self.params["control_mode"] == "equal"
                else action
            )

        if send_action and command is not None:
            send_started = time.perf_counter()
            self.robot.send_action(command)
            send_ms = (time.perf_counter() - send_started) * 1000.0

        now = time.perf_counter()
        if baseline_event == "completed":
            self._log("空载力矩基线已记录；负载偏差仅用于当前姿态附近的相对比较。")
        elif baseline_event == "error":
            self._log(self.torque_monitor.last_error, "WARNING")
        torque_snapshot = self.torque_monitor.snapshot(now)

        total_ms = (time.perf_counter() - tick_started) * 1000.0
        actual_fps = 0.0
        if self._last_tick is not None:
            elapsed = now - self._last_tick
            actual_fps = 1.0 / elapsed if elapsed > 0 else 0.0
        self._last_tick = now

        if now - self._last_telemetry >= 0.1:
            self._last_telemetry = now
            self._emit(
                "telemetry",
                leader=action,
                follower=observation,
                observation_monotonic=observation_monotonic,
                torque=torque_snapshot,
                overload=self.overload_info,
                fps=actual_fps,
                controlling=send_action,
                automatic=self.auto_tracking,
                observe_ms=observe_ms,
                leader_ms=leader_ms,
                send_ms=send_ms,
                total_ms=total_ms,
            )

    def _find_overload(
        self, observation: dict[str, Any], filtered_torque: dict[str, Any]
    ) -> tuple[str, float, str] | None:
        limit = float(self.params["torque_limit"])
        readings = []
        for joint in JOINTS:
            sources = (
                ("raw", observation.get(f"{joint}.torque", 0.0)),
                ("filtered", filtered_torque.get(joint, 0.0)),
            )
            for source, value in sources:
                try:
                    torque = float(value)
                except (TypeError, ValueError):
                    continue
                if math.isfinite(torque) and abs(torque) >= limit:
                    readings.append((joint, torque, source))
        if not readings:
            return None
        return max(readings, key=lambda item: abs(item[1]))

    def _engage_overload_lock(
        self, observation: dict[str, Any], joint: str, torque: float, source: str
    ) -> None:
        """Hold the measured pose once, then block teleop and visual servo."""
        if not self.robot:
            return
        self.robot.send_action(self._observation_to_action(observation))
        self.teleoping = False
        was_auto = self.auto_tracking
        self._clear_auto_state()
        self._equal_filter.clear()
        self.torque_monitor.cancel_baseline()
        self.overload_info = {
            "joint": joint,
            "torque": torque,
            "source": source,
            "limit": float(self.params["torque_limit"]),
            "detected_at": time.time(),
        }
        source_text = "滤波力矩" if source == "filtered" else "原始力矩"
        message = (
            f"过载锁定：{joint} {source_text} {torque:+.2f} Nm，"
            "已停止所有跟随并保持当前姿态，等待用户确认回零。"
        )
        self._set_state("overload", message)
        if was_auto:
            self._emit_auto_status("overload", message)
        self._log(message, "WARNING")

    @staticmethod
    def _center_speed(raw: object) -> float:
        speed = float(raw)
        if not MIN_CENTER_SPEED <= speed <= MAX_CENTER_SPEED:
            raise ValueError(f"追踪速度须在 {MIN_CENTER_SPEED:g}–{MAX_CENTER_SPEED:g}°/s 之间")
        return speed

    def _handle_command(self, command: str, payload: dict[str, Any]) -> None:
        if command == "params":
            self._set_params(payload)
        elif command == "connect":
            self._connect(payload.get("ports", self.ports))
        elif command == "start":
            self._start_teleop()
        elif command == "stop":
            self._stop_teleop()
        elif command == "center_start":
            axes = payload.get("center_axes")
            horizontal_joint = payload.get("horizontal_joint")
            vertical_joint = payload.get("vertical_joint")
            approach = payload.get("approach") is True
            if (
                payload.get("confirmed") is not True
                or not isinstance(axes, str) or axes not in CENTER_AXIS_MODES
                or not isinstance(horizontal_joint, str) or horizontal_joint not in CENTER_WRIST_JOINTS
                or not isinstance(vertical_joint, str) or vertical_joint not in CENTER_WRIST_JOINTS
                or horizontal_joint == vertical_joint
            ):
                self._emit_auto_status("blocked", "请确认两轴分别对应不同腕部关节")
                return
            if approach and axes != "both":
                self._emit_auto_status("blocked", "接近需要启用水平、垂直双轴对中")
                return
            try:
                speed = self._center_speed(payload.get("speed_deg_s", DEFAULT_CENTER_SPEED))
                tag_size_mm = 50.0
                target_mm = 250.0
                if approach:
                    speed = min(speed, MAX_APPROACH_SPEED_DEG_S)
                    tag_size_mm = float(payload["tag_size_mm"])
                    target_mm = float(payload["target_distance_mm"])
                    if not 10.0 <= tag_size_mm <= 300.0 or not MIN_APPROACH_TARGET_MM <= target_mm <= 800.0:
                        raise ValueError(f"请检查边长（10–300 mm）与目标距离（{MIN_APPROACH_TARGET_MM:g}–800 mm）")
            except (KeyError, TypeError, ValueError) as exc:
                self._emit_auto_status("blocked", f"跟踪参数无效：{exc}")
                return
            self._start_auto({
                **payload, "developer": True, "config": {
                    "servo_mode": "center_ik", "step_deg": speed / CENTER_CONTROL_HZ, "speed_deg_s": speed,
                    "center_tolerance": 0.02, "max_travel_deg": 12.0,
                    "horizontal_joint": horizontal_joint, "vertical_joint": vertical_joint,
                    "horizontal_sign": payload.get("horizontal_sign"),
                    "vertical_sign": payload.get("vertical_sign"),
                    "tag_size_mm": tag_size_mm, "target_distance_mm": target_mm,
                    "distance_tolerance_mm": 12.0,
                },
            })
        elif command == "center_speed":
            if self.auto_tracking and self.auto_config is not None and self.auto_config.servo_mode == "center_ik":
                try:
                    speed = self._center_speed(payload.get("speed_deg_s"))
                except (TypeError, ValueError):
                    return
                if self._tag_center_ik.approach_enabled:
                    speed = min(speed, MAX_APPROACH_SPEED_DEG_S)
                step = speed / CENTER_CONTROL_HZ
                self.auto_config = replace(self.auto_config, speed_deg_s=speed, step_deg=step)
                self.robot.config.pos_vel_velocity = speed
                self.robot.config.max_relative_target = max(0.2, step * 1.25)
        elif command == "auto_start":
            self._emit_auto_status("blocked", "旧版视觉运动模式已禁用，请使用 IK 对中")
        elif command == "auto_stop":
            if self.auto_tracking or self.state == "auto_track":
                self._stop_auto("用户停止视觉跟随，已保持当前姿态。")
        elif command == "vision_target":
            self._set_vision_target(payload.get("target"))
        elif command == "reload_camera_calibration":
            if self.auto_tracking:
                self._log("跟随运行中不能重载相机标定。", "WARNING")
            else:
                self._whole_arm_servo = None
                self._log("相机标定缓存已清除；下次启动跟随将重新加载。")
        elif command == "home":
            self._home_command()
        elif command == "overload_home":
            self._home_after_overload()
        elif command == "disconnect":
            self._disconnect_pair()
        elif command == "emergency":
            self._emergency()
        elif command == "calibrate":
            self._start_calibration(payload["kind"], payload.get("ports", self.ports))
        elif command == "calibration_apply":
            self._apply_calibration()
        elif command == "calibration_cancel":
            self._cancel_calibration()
        elif command == "torque_baseline_start":
            self._start_torque_baseline()
        elif command == "torque_baseline_cancel":
            self._cancel_torque_baseline()
        elif command == "torque_baseline_clear":
            self._clear_torque_baseline()
        elif command == "shutdown":
            self._shutdown()
        else:
            self._log(f"忽略未知命令：{command}", "WARNING")

    def _start_torque_baseline(self) -> None:
        if self.state != "connected" or self.teleoping or not self.robot:
            self._log("记录基线前请连接设备并停止遥操作。", "WARNING")
            return
        if self.torque_monitor.collecting:
            return
        self.torque_monitor.start_baseline()
        self._log("开始记录 3 秒空载力矩基线；请保持 Follower 静止、无外部接触。")

    def _cancel_torque_baseline(self) -> None:
        if self.torque_monitor.collecting:
            self.torque_monitor.cancel_baseline()
            self._log("已取消本次基线记录，原基线保持不变。")

    def _clear_torque_baseline(self) -> None:
        self.torque_monitor.clear_baseline()
        self._log("空载力矩基线已清除。")

    def _set_params(self, values: dict[str, Any]) -> None:
        try:
            speed = float(values["speed"])
            fps = float(values["fps"])
            max_relative = float(values["max_relative"])
            mode = str(values.get("control_mode", self.params["control_mode"]))
            filter_alpha = float(values.get("filter_alpha", self.params["filter_alpha"]))
            drive_speed = float(values.get("drive_speed", self.params["drive_speed"]))
            torque_limit = float(values.get("torque_limit", self.params["torque_limit"]))
            if not 5.0 <= speed <= 60.0:
                raise ValueError("速度必须在 5–60°/s 之间")
            if not 10.0 <= fps <= 60.0:
                raise ValueError("控制频率必须在 10–60 Hz 之间")
            if not 0.1 <= max_relative <= 6.0:
                raise ValueError("单步限幅必须在 0.1–6.0° 之间")
            if mode not in CONTROL_MODES:
                raise ValueError(f"未知控制模式：{mode}")
            if not 0.05 <= filter_alpha <= 1.0:
                raise ValueError("滤波响应必须在 0.05–1.00 之间")
            if not MIN_DRIVE_SPEED <= drive_speed <= MAX_DRIVE_SPEED:
                raise ValueError(
                    f"驱动速度必须在 {MIN_DRIVE_SPEED:.0f}–{MAX_DRIVE_SPEED:.0f}°/s 之间"
                )
            if not MIN_TORQUE_LIMIT_NM <= torque_limit <= MAX_TORQUE_LIMIT_NM:
                raise ValueError(
                    f"扭矩上限必须在 {MIN_TORQUE_LIMIT_NM:.0f}–{MAX_TORQUE_LIMIT_NM:.0f} Nm 之间"
                )
        except (KeyError, TypeError, ValueError) as exc:
            self._log(f"参数未应用：{exc}", "ERROR")
            return

        if (self.teleoping or self.auto_tracking) and mode != self.params["control_mode"]:
            self._log("运动运行中不能切换控制模式；请先停止当前运动。", "WARNING")
            return

        # A smaller per-frame clamp becomes a second, hidden velocity limit in
        # standard mode. Equal/direct modes leave the standard speed/clamp unused.
        required_relative = speed / fps
        if mode == "standard" and max_relative < required_relative:
            self._log(
                f"单步 {max_relative:.2f}° 会把速度压到 {fps * max_relative:.1f}°/s；"
                f"已联动为 {required_relative:.2f}°。",
                "WARNING",
            )
            max_relative = required_relative

        mode_changed = mode != self.params["control_mode"]
        torque_limit_changed = torque_limit != self.params["torque_limit"]
        self.params = {
            "speed": speed,
            "fps": fps,
            "max_relative": max_relative,
            "control_mode": mode,
            "filter_alpha": filter_alpha,
            "drive_speed": drive_speed,
            "torque_limit": torque_limit,
        }
        if mode_changed:
            self._equal_filter.clear()
        if not self.auto_tracking:
            self._restore_drive_config()
        self._emit("params", **self.params)
        if torque_limit_changed:
            self._log(
                f"软件扭矩上限已设为 {torque_limit:.1f} Nm；"
                "原始或滤波力矩超限将触发锁定。"
            )
        if mode == "equal":
            self._log(
                f"等量滤波：复制 Leader 舵机目标，滤波响应 {filter_alpha:.2f}，"
                f"驱动速度 {drive_speed:.1f}°/s；不应用关节速度和单步限幅。"
            )
        elif mode == "direct":
            self._log(
                f"无滤波 1:1：原样转发 Leader 舵机目标，驱动速度 {drive_speed:.1f}°/s；"
                "不应用滤波、关节速度和单步限幅。"
            )
        else:
            effective_speed = min(speed, fps * max_relative)
            self._log(
                f"控制参数：{speed:.1f}°/s，{fps:.0f} Hz，单步 {max_relative:.2f}°；"
                f"理论跟随上限 {effective_speed:.1f}°/s"
            )

    def _connect(self, ports: dict[str, str]) -> None:
        if self.robot is not None or self.leader is not None or self.state == "calibrating":
            self._log("当前已有设备连接或校准任务，忽略重复连接。", "WARNING")
            return

        self.ports = dict(ports)
        self._set_state("connecting", "正在连接 Leader 和 Follower")
        try:
            self.leader, self.robot = self.pair_factory(self.ports, dict(self.params))
            self._log(f"连接 Leader：{self.ports['leader']}")
            self.leader.connect()
            self._log(f"连接 Follower：{self.ports['follower']}（夹爪须处于闭合零位）")
            self.robot.connect()
            self._set_params(self.params)
            self._last_tick = None
            self._set_state("connected", "设备已连接，可以开始遥操作")
            self._log("两臂连接完成；尚未开始发送 Leader 动作。")
        except Exception as exc:
            self._log(f"连接失败：{exc}", "ERROR")
            self._cleanup_pair(emergency=False)
            self._set_state("error", str(exc))

    def _start_teleop(self) -> None:
        if self.state != "connected" or not self.robot or not self.leader:
            self._log("请先完成两臂连接，再开始遥操作。", "WARNING")
            return
        if self.torque_monitor.collecting:
            self._log("基线记录期间不能开始遥操作；请等待完成或取消记录。", "WARNING")
            return
        if not self.robot.is_connected or not self.leader.is_connected:
            raise RuntimeError("设备状态不一致，请重新连接")
        self._last_tick = None
        self.teleoping = True
        self._set_state("teleop", "遥操作运行中")
        if self.params["control_mode"] == "equal":
            self._log(
                f"等量滤波遥操作已开始；驱动速度 {self.params['drive_speed']:.1f}°/s，"
                "不启用关节速度或单步限幅。"
            )
        elif self.params["control_mode"] == "direct":
            self._log(
                f"无滤波 1:1 遥操作已开始；舵机目标逐帧原样转发，"
                f"驱动速度 {self.params['drive_speed']:.1f}°/s。"
            )
        else:
            self._log("遥操作已开始；速度和限幅调整会实时生效。")

    def _stop_teleop(self) -> None:
        if not self.teleoping:
            return
        self.teleoping = False
        self._set_state("homing", "遥操作已停止，正在回零")
        try:
            self._home()
            self._set_state("connected", "回零流程完成，设备仍保持连接")
        except Exception:
            self.teleoping = False
            raise

    def _home_after_overload(self) -> None:
        if self.state != "overload" or not self.robot:
            self._log("当前不处于过载锁定状态，忽略过载回零请求。", "WARNING")
            return
        self._set_state("homing", "用户已确认，正在执行过载后回零")
        self._home()
        self.torque_monitor.reset_filter()
        self.overload_info = None
        self._set_state("connected", "过载回零完成，已解除锁定；请排查过载原因后再操作")

    def _home_command(self) -> None:
        if self.state != "connected" or not self.robot:
            self._log("当前不能回零：请先连接设备并停止遥操作。", "WARNING")
            return
        if self.torque_monitor.collecting:
            self._log("基线记录期间不能自动回零；请等待完成或取消记录。", "WARNING")
            return
        self._set_state("homing", "正在执行自动回零")
        self._home()
        self._set_state("connected", "回零流程完成")

    def _home(self) -> None:
        if not self.robot or not self.robot.is_connected:
            return
        config = self.robot.config
        old_speed = config.pos_vel_velocity
        old_max_relative = config.max_relative_target
        home_speed = min(float(self.params["speed"]), 15.0)
        self._log(f"执行两阶段回零；回零速度上限 {home_speed:.1f}°/s。")
        try:
            # safe_zero already interpolates in small frames. Disable the outer
            # relative clamp only during homing so that clamp cannot truncate it.
            config.pos_vel_velocity = home_speed
            config.max_relative_target = None
            self.robot.safe_zero(exit_on_complete=False)
        finally:
            config.pos_vel_velocity = old_speed
            config.max_relative_target = old_max_relative

    def _disconnect_pair(self) -> None:
        if self.state == "calibrating":
            self._log("请先完成或取消当前校准。", "WARNING")
            return
        self.teleoping = False
        self._set_state("homing", "正在回零并断开设备")
        self._cleanup_pair(emergency=False)
        self._set_state("disconnected", "设备已断开")

    def _cleanup_pair(self, emergency: bool) -> None:
        self.teleoping = False
        self._clear_auto_state()
        self._equal_filter.clear()
        self.torque_monitor.reset()
        self.overload_info = None
        self.auto_measurement = None
        self.last_observation = None
        self._pose_history.clear()
        leader, robot = self.leader, self.robot
        self.leader = None
        self.robot = None
        self._last_tick = None

        if leader is not None:
            try:
                if leader.is_connected:
                    leader.disconnect()
            except Exception as exc:
                self._log(f"Leader 断开时出现异常：{exc}", "WARNING")

        if robot is None or not robot.is_connected:
            return

        if emergency:
            try:
                robot._emergency_disable_requested = True
                robot.disable_torque()
            except Exception as exc:
                self._log(f"Follower 软件失能时出现异常：{exc}", "ERROR")
            finally:
                # Always attempt the plug-in disconnect as well: it disables
                # each motor and closes the bus without safe_zero in this mode.
                try:
                    robot.disconnect()
                except Exception as exc:
                    self._log(f"Follower 紧急断开时出现异常：{exc}", "ERROR")
                    try:
                        robot.bus.disable_all()
                    except Exception:
                        pass
            return

        try:
            self._home_for(robot)
        except Exception as exc:
            # Still call disconnect: the plug-in has its own finally-style
            # cleanup and must be given a chance to close every motor and bus.
            self._log(f"回零时出现异常，将继续断开设备：{exc}", "WARNING")
        finally:
            # Never retry failed homing inside disconnect() after _home_for
            # restores the normal (potentially much higher) drive speed.
            robot._skip_safe_zero_on_disconnect = True
        try:
            robot.disconnect()
        except Exception as exc:
            self._log(f"Follower 断开时出现异常：{exc}", "WARNING")

    def _home_for(self, robot: Any) -> None:
        """Home a specific robot, including partially constructed pairs."""
        config = robot.config
        old_speed = config.pos_vel_velocity
        old_max_relative = config.max_relative_target
        try:
            config.pos_vel_velocity = min(float(self.params["speed"]), 15.0)
            config.max_relative_target = None
            robot.safe_zero(exit_on_complete=False)
        finally:
            config.pos_vel_velocity = old_speed
            config.max_relative_target = old_max_relative

    def _emergency(self) -> None:
        self._log("收到软件紧急失能请求：关闭力矩，不执行自动回零。", "WARNING")
        if self.state == "calibrating":
            self._cleanup_calibration()
            self._emit("calibration_done", ok=False, cancelled=True, message="校准已中止")
        else:
            self._cleanup_pair(emergency=True)
        self._set_state("disconnected", "软件紧急失能已执行；请检查现场和 24 V 电源")

    def _start_calibration(self, kind: str, ports: dict[str, str]) -> None:
        if self.state not in {"disconnected", "error"} or self.robot or self.leader:
            self._log("校准前请先断开两臂。", "WARNING")
            self._emit("calibration_done", ok=False, cancelled=False, message="请先断开两臂")
            return

        self.ports = dict(ports)
        self._set_state("calibrating", "正在准备手动零位校准")
        try:
            device = self.calibration_factory(kind, self.ports, dict(self.params))
            self.calibration_device = device
            self.calibration_kind = kind
            if kind == "follower":
                # Set this before connect as well, so a partially failed
                # calibration connection can never trigger a move to old zero.
                device._skip_safe_zero_on_disconnect = True
            device.connect(calibrate=False)
            if kind == "follower":
                device.bus.disable_all()
            self._emit("calibration_ready", kind=kind)
            self._log("校准设备已准备；现在可以手动摆位。")
        except Exception as exc:
            self._cleanup_calibration()
            self._set_state("error", str(exc))
            self._emit("calibration_done", ok=False, cancelled=False, message=str(exc))

    def _apply_calibration(self) -> None:
        device = self.calibration_device
        kind = self.calibration_kind
        if self.state != "calibrating" or device is None or kind is None:
            return
        self._emit("calibration_progress", message="正在写入新的零位和校准文件")
        try:
            from lerobot.motors import MotorCalibration

            calibration = {}
            if kind == "follower":
                for motor in device.motors.values():
                    motor.set_zero_position()
                    time.sleep(0.1)
                for name, (send_id, _recv_id) in device.config.motor_can_ids.items():
                    calibration[name] = MotorCalibration(
                        id=send_id, drive_mode=0, homing_offset=0, range_min=-90, range_max=90
                    )
            else:
                for name, motor_id in device.config.joint_ids.items():
                    device.bus.unlock(motor_id)
                    time.sleep(0.01)
                    device.bus.set_origin_point(motor_id)
                    calibration[name] = MotorCalibration(
                        id=motor_id, drive_mode=0, homing_offset=0, range_min=-90, range_max=90
                    )
            device.calibration = calibration
            device._save_calibration()
            self._log(f"{kind} 新零位已保存，共 {len(calibration)} 个关节。")
            self._cleanup_calibration()
            self._set_state("disconnected", "新零位校准已保存")
            self._emit("calibration_done", ok=True, cancelled=False, message="新零位已保存")
        except Exception as exc:
            self._cleanup_calibration()
            self._set_state("error", str(exc))
            self._emit("calibration_done", ok=False, cancelled=False, message=str(exc))

    def _cancel_calibration(self) -> None:
        if self.state != "calibrating":
            return
        self._cleanup_calibration()
        self._set_state("disconnected", "已取消校准，原校准文件未修改")
        self._emit("calibration_done", ok=False, cancelled=True, message="已取消校准")

    def _cleanup_calibration(self) -> None:
        device = self.calibration_device
        self.calibration_device = None
        self.calibration_kind = None
        if device is not None:
            try:
                if device.is_connected:
                    device.disconnect()
            except Exception as exc:
                self._log(f"校准设备断开时出现异常：{exc}", "WARNING")

    def _handle_failure(self, exc: Exception) -> None:
        self._log(f"控制异常：{exc}。为避免连续发送动作，将执行软件失能。", "ERROR")
        try:
            if self.state == "calibrating":
                self._cleanup_calibration()
            else:
                self._cleanup_pair(emergency=True)
        finally:
            self._set_state("error", str(exc))
            self._emit("operation_error", message=str(exc))

    def _shutdown(self) -> None:
        if self.state == "calibrating":
            self._cleanup_calibration()
        else:
            self._cleanup_pair(emergency=False)
        self.shutdown_requested = True
