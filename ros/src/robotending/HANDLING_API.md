# Explicit PickDock handling

The renderer calls Go; Go reserves a ROS run through Rust, starts the headless
MoveIt launcher, then begins that run. ROS owns the sequence, collision scene,
feedback and cancellation. The existing `real_arm` process remains the only CAN
owner, including motor 7. Opening the application never starts a handling cycle
or enables a motor.

Public Go requests (`POST /v1/operator`):

```json
{"action":"pickup_test"}
{"action":"collect"}
{"action":"feed"}
{"action":"cycle_stop"}
{"action":"cycle_state"}
```

Rust/socket callers use the same state/stop endpoints and the explicit two-phase
start below. The internal begin action is not exposed by the Go HTTP allowlist.

```json
{"action":"cycle_prepare","kind":"pickup_test"}
{"action":"cycle_begin","runId":"<returned-uuid>"}
```

`state.handling` / `cycle_state` returns `active`, `kind`, `stage`, `label`,
`error`, and `runId`. A launcher response does not imply physical completion.
Canceled/expired run IDs cannot begin again. Stop is independent of the Go
startup lock, cancels accepted and late ROS goals, requests position hold and
never opens a held fixture. Loss of the operator heartbeat (3 seconds), camera,
fresh joints, or expected control mode also stops the cycle. A stopped task never
automatically resumes. A live image edge correction is a phase of the active run,
not a task stop or a new run.

## Geometry and requirements

The three locations describe identical PickDock bases, as confirmed by the
operator. `pickup_test` requires **only fixture**. `collect` requires fixture and
output_tray; `feed` requires input_tray and fixture. A manually confirmed radar
point (`source=manual-search`) is sufficient even when no Tags are visible during
calibration. Saved MySQL locations are rough search references (`motionReady=false`),
not executable grasp poses. The marker's Z is never interpreted as table height.
Both 40 mm, 25h9 Tags 0 and 2 are reacquired in fresh, stationary camera frames.
The source assembly pose is fitted jointly from all eight corners; the two Tags
are on perpendicular faces. Each printed square may be mounted at one of four
quarter turns: all 16 combinations are fitted against unchanged CAD pad centers
and 40 mm size, requiring an unambiguous solution and ≤10 px (operator-configured station tolerance) reprojection error.
The grasp is not their midpoint. The selected
UGREEN gripper camera must use 480p and the configured camera mounting estimate.
Display FOV settings never change motion geometry.

The meshes in `models/pickdock-*.stl` were exported in millimetres from the
user's `cad/cnc-fixture/B601-PickDock.FCStd`; source SHA-256 and dimensions are in
`models/pickdock.json`. The original CAD is unchanged. CAD +X is the closing
axis, +Y points into the cassette, +Z points up. Tag 0 has origin
(-11,-49.4,41.5) mm and Rx(+90°); Tag 2 has origin (0,-98,4) mm and identity
rotation. The pocket floor is Z=74 mm, top approximately 91 mm, inner span
40 mm. The fingertip target is (0,0,80) mm, leaving 6 mm floor clearance.
The 14 mm locating peg must be cleared before horizontal motion.

## Sequence

1. Confirm enabled stationary feedback, camera, MySQL references and planning
   services. Do not issue enable implicitly.
2. Align joint 1 to the marker bearing, raise the actual tool by 40–80 mm for a
   manual point, then look for both Tags. If needed, pitch the camera down in
   bounded steps while keeping the raised TCP position fixed. Manual searches
   do not manufacture a CAD pose or descend toward an assumed table height.
   The observation must lie within 250 mm and 45° of the coarse XY search point.
   Previously measured Tag references retain their 35 mm reacquisition bound
   and can additionally use reachable oblique viewpoints.
   Two fresh decoded frames interrupt the current search trajectory, then small
   wrist corrections center the pair before localization. A decoded but invalid
   CAD pose reports its localization error; it does not resume blind searching.
   A missing Tag after the bounded search or an unreachable/colliding path stops
   the task.
3. Commit the measured source and any destination to MySQL before opening the
   gripper. If an operator has changed either reference, restart localization.
   MoveIt and the radar use the saved board origin. The next run searches from
   that location and observes the workpiece again.
   Fully open to 57 mm and require a reached result with measured opening ≥56.5 mm.
   Center Tag 0, then reacquire its board pose using the mounting direction
   established by the pair. It must agree with the pair within 6 mm and 3°.
   The grasp lifts the entire Tag 0 cassette (black housing and white jaws).
   Its 98 mm housing cannot fit inside the 57 mm gripper: use the 40 mm top-access
   pockets. Move to 40 mm in front of the pocket center at 60 mm above the grasp,
   translate horizontally over the pockets, then insert downward. The closed
   front wall is never treated as an entrance.
   MoveIt checks the whole entry with 3 mm interpolation, executed as one action
   rather than stopping/restarting every 5 mm. The total entry travel is ≤250 mm.
   During that action, new camera frames are matched to joint feedback within
   80 ms. Visible marker corners must agree with the frozen CAD pose within
   20 px RMS. Early loss of a marker predicted to be readable stops the action.
   Close-range clipping, grazing angles and back-facing markers may make both
   Tags disappear along this known path; this no longer restarts searching.
   Stale/invalid images still stop immediately. Losing both Tags is not a grasp
   trigger. Closing requires the measured tool within 1 mm / 0.8° of the target,
   a still-open gripper, and two fresh verified frames after arrival.
4. Close with a bounded 0.2 Nm motor torque; confirm sustained contact and a
   measured 37–43 mm opening. An empty close is a failure, never a successful pick.
5. Attach the cassette collision mesh, lift 60 mm to unseat the locating peg,
   then retract 60 mm. The test returns to the same base. Transfers use the
   corresponding calibrated and re-observed Tag 2 destination base.
6. Descend to the seating position, confirm full opening, detach the cassette,
   retreat vertically and enter hold. Each transition follows an action result
   and measured position, never a fixed sleep presented as successful motion.

After localization, MoveIt checks the measured table, base and cassette meshes
as well as the robot. Before first localization, search preserves existing
environment objects and checks the robot; no fictitious fixture/table pose is
inserted from the manual marker. Only
finger/fixture contact while gripping and fixture/base mating contact are
allowed. Arm/gripper body collisions remain prohibited. Go persists the requested joint speed (1–10°/s, default 4°/s) in local MySQL
`handling_settings`. ROS reads and validates it before any motion on every run;
unavailable or invalid database data aborts startup. It freezes that value for
the entire run. Gross paths use the saved speed ceiling; fine Cartesian paths use half
that value. Local acceleration and braking ramps ease starts and stops and slow down at
sharp bends. Every original collision-checked joint segment is retained.
Time stretching bounds 20 Hz command speed changes (at most 6°/s² for gross
motion, half for fine motion, reduced for slower settings). Translation remains ≤5 mm/s and scales down for settings below 4°/s. These are planned
limits; the physical driver retains its feedback, following-error and thermal
checks. The gripper's runtime MIT controller bounds torque, slew and duration,
without storing motor parameters or changing zero offsets.

A local unreleased-payload record is written **before** closing and removed only
after confirmed opening at the base. A restart cannot silently forget a held
fixture. After an interrupted grip, manually support and place the fixture,
fully open the gripper, and disable the arm. Then an explicit socket
`{"action":"cycle_reset"}` clears the record; it sends no motion. The next
scene setup removes only this feature's stale attachment.

The horizontal-table check is evaluated in `base_link` after compensating the
current arm pose and camera mounting. For residual tilt above 9.9°, ROS fits
base-frame XYZ and yaw on the level table directly to the measured corners.
Each Tag must agree within 2 px RMS and each corner within 4 px. An inconsistent
fit during search gets one collision-checked 25 mm upward viewpoint change and
a fresh localization attempt. Four stationary frames must agree. The subsequent
Tag 0 check uses the same level constraint when the source required refitting.
The independently checked dual-Tag pose supplies the grasp target.
Camera mounting remains the station estimate. Dual-tag fitting verifies the
CAD relationship and repeatability, not independent hand-eye accuracy. A clear
workcell and supervised first run are necessary: monocular YOLO rectangles do
not provide 3D obstacle geometry, and these CAD collision objects do not model
unmeasured clutter. Hardware-free tests and planning checks cannot establish
physical grasp success; that is verified by the operator's real fixture test.

The operator state includes `returningZero` throughout mode acceptance and the
zero-pose action. The existing `return_zero` command moves to calibrated joint
zeros; it does not rewrite encoder zero offsets. The UI button is green while
idle and red while that operation is pending/executing. Camera annotations keep
objects unnamed/red and show decoded `AprilTag 0` / `AprilTag 2` in green.

Go handles `handling_settings` (read) and `handling_settings_save` with
`speedDegS` directly against MySQL; neither sends a station/motion command.
Responses contain `speedDegS`, `minSpeedDegS` and `maxSpeedDegS`. The existing ROS
`cycle_state` API includes the actual run's `speedDegS` (null before loading),
also available through Rust CLI. The older tracking-mode `speed` action remains
separate. Schema migration only inserts the initial 4°/s row when missing and
never overwrites a saved speed on upgrade.
