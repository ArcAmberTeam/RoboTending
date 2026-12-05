"""Conservative static-sample checks, independent of Tk and hardware."""
import math
from visual_servo import SERVO_JOINTS


def validate_static_capture(history, frame_time, now, samples):
    if not math.isfinite(frame_time) or not 0 <= now - frame_time <= 0.65:
        raise ValueError("图像已过期，请等待实时标签")
    recent = [(stamp, pose) for stamp, pose in history if now - 1.2 <= stamp <= now]
    if len(recent) < 6 or recent[-1][0] - recent[0][0] < 0.8:
        raise ValueError("请保持静止至少 1 秒，等待连续关节反馈")
    if now - recent[-1][0] > 0.25 or any(b[0] - a[0] > 0.25 for a, b in zip(recent, recent[1:])):
        raise ValueError("关节反馈过期或中断，不能采样")
    if not recent[0][0] <= frame_time <= recent[-1][0] + 0.1:
        raise ValueError("图像与静止关节反馈时间未对齐，请稍后采集")
    for joint in SERVO_JOINTS:
        values = [float(pose[f"{joint}.pos"]) for _, pose in recent]
        if not all(math.isfinite(value) for value in values) or max(values) - min(values) > 0.15:
            raise ValueError("机械臂仍在运动，请停止摆位并保持静止至少 1 秒")
    pose = recent[-1][1]
    for sample in samples:
        old = sample.get("observation", {})
        if all(f"{joint}.pos" in old for joint in SERVO_JOINTS) and max(abs(pose[f"{joint}.pos"] - old[f"{joint}.pos"]) for joint in SERVO_JOINTS) < 2.0:
            raise ValueError("与已有臂形过于接近，请改变肩肘或腕部姿态后再采集")
