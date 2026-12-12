"""Feedback-driven, torque-bounded motor 7 control on the existing CAN owner."""

import math
import time

from motorbridge import Mode
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.task import Future
from rebotarm_msgs.action import Grip


OPEN_RAD = -5.0
OPEN_M = .057
SPEED_RAD_S = .5
MAX_TORQUE_NM = .3


class GripServo:
    """Pure control law; hardware writes and ROS handles remain in GripperDrive."""
    def __init__(self, position, target, torque, now):
        self.reference = self.previous = position
        self.target, self.torque = target, torque
        self.at = now
        self.contact_at = self.reached_at = None
        self.contact = False

    def step(self, position, velocity, now):
        if not all(math.isfinite(v) for v in (position, velocity, now)) or not -5.05 <= position <= .05:
            raise RuntimeError("夹爪反馈超出有效范围")
        dt = min(.05, max(0., now-self.at))
        self.at = now
        self.reference += max(-SPEED_RAD_S*dt, min(SPEED_RAD_S*dt, self.target-self.reference))
        effort = max(-self.torque, min(self.torque, 1.2*(self.reference-position)-.12*velocity))
        reached = abs(position-self.target) <= .035 and abs(velocity) <= .04
        self.reached_at = (self.reached_at if self.reached_at is not None else now) if reached else None
        gripping = (self.target > position+.1 and position < -.2 and abs(velocity) < .04
                    and abs(position-self.previous) < .008 and effort >= .8*self.torque)
        self.contact_at = (self.contact_at if self.contact_at is not None else now) if gripping else None
        self.contact = self.contact_at is not None and now-self.contact_at >= .4
        self.previous = position
        return effort, self.reached_at is not None and now-self.reached_at >= .2, self.contact

    def hold(self, position):
        # Preserve bounded squeeze on an already held object; never open on stop.
        if not self.contact:
            self.reference = self.target = position


class GripperDrive:
    def __init__(self, owner):
        self.owner = owner
        self.powered = self.reserved = False
        self.run = None
        self.servo = None
        self.epoch = self.reserved_epoch = 0
        self.server = ActionServer(owner, Grip, "/rebotarm/gripper/move", self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)

    def ready(self):
        o = self.owner
        return (o.motion and not o.test_wrist and o.granted and o.mode in {"hold", "rviz"}
                and o.healthy() and not o.goal_reserved and o.active is None)

    def on_goal(self, goal):
        if (not self.ready() or self.reserved
                or not math.isfinite(goal.opening_m) or not 0 <= goal.opening_m <= OPEN_M
                or not math.isfinite(goal.max_torque_nm) or not .05 <= goal.max_torque_nm <= MAX_TORQUE_NM):
            return GoalResponse.REJECT
        self.reserved = True
        self.reserved_epoch = self.epoch
        return GoalResponse.ACCEPT

    async def execute(self, handle):
        try:
            if not self.ready() or self.reserved_epoch != self.epoch or handle.is_cancel_requested:
                raise RuntimeError("夹爪需要已使能且静止的机械臂，且动作未被取消")
            o = self.owner
            position = o.raw_sample[6]
            if not -5.05 <= position <= .05: raise RuntimeError("夹爪电机位置不在 -5～0 rad 范围内")
            if not self.powered:
                if o.states[6].status_code != 0: raise RuntimeError("夹爪已被其他控制器使能")
                motor = o.arm.motors[6]
                # Runtime mode/watchdog only: never store motor parameters or reset zero.
                motor.ensure_mode(Mode.MIT, 100)
                motor.set_can_timeout_ms(500)
                motor.send_mit(0., 0., 0., 0., 0.)
                self.powered = True
                motor.enable()
            now = time.monotonic()
            self.servo = GripServo(position, handle.request.opening_m/OPEN_M*OPEN_RAD,
                                   handle.request.max_torque_nm, now)
            done = Future()
            self.run = handle, done, now+18.
            return await done
        except Exception as error:
            self.reserved = False
            handle.abort()
            return Grip.Result(message=str(error))

    def finish(self, *, reached=False, contact=False, message="", canceled=False):
        if self.run is None: return
        handle, done, _ = self.run
        self.run = None
        self.reserved = False
        if canceled: handle.canceled()
        elif reached or contact: handle.succeed()
        else: handle.abort()
        position = self.owner.raw_sample[6] if self.owner.raw_sample else 0.
        done.set_result(Grip.Result(reached=reached, contact=contact,
            opening_m=max(0., min(OPEN_M, position/OPEN_RAD*OPEN_M)), message=message))

    def update(self, now):
        if not self.powered: return
        o = self.owner
        if not o.granted or not o.healthy():
            self.finish(message="夹爪反馈或机械臂授权中断")
            return
        if o.states[6].status_code not in (0, 1): raise RuntimeError("夹爪电机状态异常")
        if self.run is not None:
            handle, _, deadline = self.run
            if handle.is_cancel_requested:
                self.hold()
                self.finish(canceled=True, message="夹爪动作已停止")
            elif now >= deadline:
                self.hold()
                self.finish(message="夹爪动作超时")
        if self.servo is None: return
        effort, reached, contact = self.servo.step(o.raw_sample[6], o.states[6].vel, now)
        o.arm.motors[6].send_mit(0., 0., 0., 0., effort)
        if self.run is not None:
            self.run[0].publish_feedback(Grip.Feedback(
                opening_m=max(0., o.raw_sample[6]/OPEN_RAD*OPEN_M), torque_nm=float(o.states[6].torq)))
            if reached or contact:
                self.finish(reached=reached, contact=contact,
                    message="夹爪到位" if reached else "检测到夹持接触")

    def hold(self):
        if self.servo is not None and self.owner.raw_sample is not None:
            self.servo.hold(self.owner.raw_sample[6])

    def stop(self, reason="夹爪动作已停止"):
        self.epoch += 1
        self.hold()
        self.finish(message=reason)

    def disable(self, *, force=False):
        self.epoch += 1
        self.finish(message="夹爪已失能")
        if self.powered or force: self.owner.arm.motors[6].disable()
        self.powered = False
        self.servo = None
