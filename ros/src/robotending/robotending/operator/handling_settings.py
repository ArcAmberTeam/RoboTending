"""ROS reads the Go-managed MySQL speed once, before starting any motion."""
import math
from .location_store import connect

DEFAULT_SPEED_DEG_S = 14.
MIN_SPEED_DEG_S = 1.
MAX_SPEED_DEG_S = 14.


def validate_speed(value):
    if (type(value) not in (float, int) or not math.isfinite(value)
            or not MIN_SPEED_DEG_S <= value <= MAX_SPEED_DEG_S):
        raise ValueError("MySQL 机械臂速度必须为 1–14 °/s")
    return float(value)


class HandlingSettings:
    def __init__(self, connection=connect): self.connection = connection

    def load(self):
        try:
            with self.connection() as db:
                with db.cursor() as cursor:
                    cursor.execute("SELECT speed_deg_s FROM handling_settings WHERE id = 1")
                    row = cursor.fetchone()
        except Exception as error:
            raise ValueError(f"读取本地 MySQL 速度失败：{error}") from error
        return validate_speed(float(row[0]) if row is not None else DEFAULT_SPEED_DEG_S)
