# AprilTag location references

Frontend → Go → Rust bridge → ROS operator → local MySQL. All requests use the
existing `/v1/operator` HTTP endpoint / `operator.sock` JSON protocol. The three
location keys are `fixture`, `output_tray`, `input_tray`. The display uses a cross,
a cross inside a ring, and an open ring respectively.

```json
{"action":"calibration_state"}
{"action":"calibration_preview","location":"fixture","camera":"<selected-by-id>","resolution":"480p","family":"25h9","tagId":0,"size":40}
{"action":"calibration_save","location":"fixture","draft":"<returned-uuid>","xMm":50,"yMm":300}
```

State returns detected tags (all IDs in the configured family), saved locations,
selected camera/profile and Tag side length in mm. `configured` is true when
fixture and output tray have saved references; input tray is optional. This is
configuration completeness, not a motor-enable or trajectory-safety predicate.
The explicit PickDock executor is documented in [HANDLING_API.md](HANDLING_API.md);
its test requires only the fixture reference and reacquires live Tags before gripping.

Preview requires the existing gripper camera at 640×480, a unique sufficiently
large Tag, a fresh image and joint feedback (0.25 s), a stationary joint history
(at least 0.15 s, variation ≤0.15°), and an image/joint timestamp difference
≤0.08 s. Disabled, read-only and hold modes are permitted when no task is busy.
The user selects a visible Tag when multiple candidates are present. Pose uses
the configured Tag size, station focal estimate and camera mounting transform.
There is no database write or movement during preview.

The returned draft contains the point in a frozen tool reference: screen X is
-TCP Y, screen Y is TCP X, distances are mm. User edits are limited to ±500 mm.
Angle to X is `atan2(y,x)` in degrees; angle to Y is `wrap(90-angleX)`.
Editing an angle preserves radius unless the square display bound requires
clamping; editing distances/coordinates recomputes both angles. Distances to
the X/Y axes are `abs(y)` / `abs(x)`.

Confirmation requires the corresponding unexpired draft (5 min) and unchanged
camera/profile. It transforms the edited XY back into `base_link`, preserving
the Tag's original tool-relative Z and orientation. Cancel only discards the
UI draft. No motion command is sent. The record is a Tag reference, not a fully
calibrated fixture origin or a validated grasp pose; `source=station-estimate`
and `motionReady=false` make this explicit for future consumers.

MySQL database `robotending`, table `calibration_locations`, stores one JSON
payload per location with timestamps. The payload includes the base-frame 4×4
transform, captured reference transform, Tag identity/size, camera/profile and
confirmed edited point. Reads reproject saved points into the current tool
frame when feedback is fresh. Saved snapshot coordinates remain available
offline. A dedicated worker owns database I/O; ROS threads capture geometry
before submitting any work. Failures are reported and never acknowledged as
successful saves. Restarting the operator reloads records from MySQL.

The packaged desktop depends on MySQL and `python3-pymysql`. The root installer
configures `rt_station_<operator uid>` with Unix-socket OS-user authentication
and SELECT/INSERT/UPDATE permission on this table only. No password or external
database listener is added. To provision a workstation manually:

```bash
sudo apt-get install mysql-server python3-pymysql
sudo bash deploy/develop/desktop/configure-database kihon
```

ROS defaults to `/var/run/mysqld/mysqld.sock` and `robotending`; optional
`ROBOTENDING_MYSQL_SOCKET`, `ROBOTENDING_MYSQL_USER`, and
`ROBOTENDING_MYSQL_DATABASE` allow an explicitly provisioned local database.
Tests inject an in-memory store; target validation uses a separate temporary
database, never fictitious production locations.
