# Search points and AprilTag location references

Frontend → Go → Rust bridge → ROS operator → local MySQL. All requests use the
existing `/v1/operator` HTTP endpoint / `operator.sock` JSON protocol. The three
location keys are `fixture`, `output_tray`, `input_tray`. The display uses a cross,
a cross inside a ring, and an open ring respectively.

```json
{"action":"calibration_state"}
{"action":"calibration_begin","location":"fixture"}
{"action":"calibration_save","location":"fixture","draft":"<returned-uuid>","xMm":50,"yMm":300}
```

The UI uses `calibration_begin`: fresh, stationary joint feedback freezes a
horizontal radar reference. It needs no camera, visible Tag, or Tag identity.
Confirmation saves `source=manual-search`, `searchPoint` in `base_link`, the
frozen reference and edited point in MySQL. `motionReady=false`: this is only
a coarse search location, not a measured tabletop or grasp pose. Its Z belongs
to the radar plane and must never be used as the table height. At startup the
handling executor aligns, raises and looks down, then reacquires live Tags.
The test requires only `fixture`; no tray reference is required.

The existing Tag-based preview remains available to ROS/socket clients:

```json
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
≤0.08 s. Disabled, read-only, hold and RViz modes are permitted when no task is busy
and the measured joint history is stationary.
The user selects a visible Tag when multiple candidates are present. Pose uses
the configured Tag size, station focal estimate and camera mounting transform.
There is no database write or movement during preview.

The draft freezes the reference: screen X is right, screen Y is forward,
distances are mm. Manual points use the horizontal projection of TCP heading;
Tag previews retain their original TCP reference. User edits are limited to ±500 mm.
Angle to X is `atan2(y,x)` in degrees; angle to Y is `wrap(90-angleX)`.
Editing an angle preserves radius unless the square display bound requires
clamping; editing distances/coordinates recomputes both angles. Distances to
the X/Y axes are `abs(y)` / `abs(x)`.

Confirmation requires the corresponding unexpired draft (5 min). A Tag preview
also requires unchanged camera/profile. It transforms edited XY into `base_link`, preserving
the Tag's original tool-relative Z and orientation. Cancel only discards the
UI draft. No motion command is sent. A Tag record is a reference, not a fully
calibrated fixture origin or a validated grasp pose; `source=station-estimate`
and `motionReady=false` make this explicit for future consumers.

MySQL database `robotending`, table `calibration_locations`, stores one JSON
payload per location with timestamps. Manual records contain `searchPoint` and
no invented Tag transform or identity. Tag records include the base-frame 4×4
transform, captured reference transform, Tag identity/size, camera/profile and
confirmed edited point. Reads reproject saved points into the current radar
frame when feedback is fresh. Saved snapshot coordinates remain available
offline. A dedicated worker owns database I/O; ROS threads capture geometry
before submitting any work. Failures are reported and never acknowledged as
successful saves. Restarting the operator reloads records from MySQL.

Successful handling localization adds `visualFix` to each contributing record
in one transaction. It contains the measured `base_link` board transform (metres),
Tag IDs, camera/profile, observation time, run ID, measured dock tilt in degrees, the independent dock transform, number of
views and spread of the predicted contact positions in millimetres. `correctionXYMm` and `bearingCorrectionDeg` are the
displacement and bearing change from this run's search hint. The radar's existing
`point` field now projects the visual fix whenever available, including through
the saved reference when joint feedback is offline. A fresh manual confirmation
replaces the record and clears its prior fix.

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
