"""Local MySQL persistence. Connection creation is the replaceable I/O seam."""
import json
import os


def connect():
    import pymysql
    return pymysql.connect(unix_socket=os.getenv("ROBOTENDING_MYSQL_SOCKET", "/var/run/mysqld/mysqld.sock"),
        user=os.getenv("ROBOTENDING_MYSQL_USER", f"rt_station_{os.getuid()}"),
        database=os.getenv("ROBOTENDING_MYSQL_DATABASE", "robotending"),
        connect_timeout=1, read_timeout=1, write_timeout=1, charset="utf8mb4")


class LocationStore:
    def __init__(self, connection=connect):
        self.connection = connection

    def load(self):
        with self.connection() as db:
            with db.cursor() as cursor:
                cursor.execute("SELECT location, payload FROM calibration_locations")
                return {kind: json.loads(payload) for kind, payload in cursor.fetchall()}

    def save(self, location, record):
        payload = json.dumps(record, ensure_ascii=False, allow_nan=False)
        with self.connection() as db:
            with db.cursor() as cursor:
                cursor.execute("INSERT INTO calibration_locations (location, payload) VALUES (%s, %s) "
                    "ON DUPLICATE KEY UPDATE payload = VALUES(payload)", (location, payload))
            db.commit()
        return self.load()

    def save_visual_fixes(self, expected, fixes):
        """Commit this cycle's fixes together unless an operator has re-marked a station."""
        with self.connection() as db:
            with db.cursor() as cursor:
                for key in sorted(fixes):
                    cursor.execute("SELECT payload FROM calibration_locations WHERE location=%s FOR UPDATE", (key,))
                    row = cursor.fetchone()
                    if row is None or json.loads(row[0]) != expected[key]:
                        raise ValueError("标定点已更改，请重新启动取放")
                    record = {**expected[key], "visualFix": fixes[key]}
                    cursor.execute("UPDATE calibration_locations SET payload=%s WHERE location=%s",
                                   (json.dumps(record, allow_nan=False), key))
            db.commit()
