# Camera and detection API

ROS owns Linux V4L2 enumeration, device selection, capture and detection. Go
serializes writes; Rust forwards the operator socket protocol. The renderer
only uses the injected ManagerAPI. Camera/vision nodes use ROS domain 42;
physical arm and operator use 43. The operator bridges vision through a
separate rclpy context, without MoveIt or the tracking node.

## ROS API (domain 42)

| Service | Type | Request / response |
| --- | --- | --- |
| `/rebotarm/camera/list` | `rebotarm_msgs/srv/ListCameras` | devices, selected_id, can_select, streaming, message |
| `/rebotarm/camera/select` | `rebotarm_msgs/srv/SelectCamera` | id → success, selected_id, message |
| `/rebotarm/camera/resolutions` | `rebotarm_msgs/srv/ListCameraResolutions` | supported profiles, configuration, can_select, message |
| `/rebotarm/camera/resolution` | `rebotarm_msgs/srv/SetCameraResolution` | camera_id + id → success, configuration, message |
| `/rebotarm/yolo/enable` | `std_srvs/srv/SetBool` | data → success, message |

`/rebotarm/camera/selected` is a retained `std_msgs/String` device path.
`/rebotarm/camera/configuration` is a retained `CameraConfiguration`: selected
camera ID, profile (id, width, height, inference_size), and a header containing
the source identity and switch timestamp. `ListCameras` also returns this
configuration and the supported resolutions. Rebuild all ROS clients when
upgrading the extended ListCameras interface.

V4L2 ENUM_FMT / ENUM_FRAMESIZES generate only supported 480p (640×480), 720p
(1280×720) and 1080p (1920×1080) profiles. MJPEG is preferred over YUYV. The
capture verifies negotiated and delivered dimensions rather than silently
accepting camera fallback. Per-camera preferences are saved atomically in
`~/.local/state/robotending/camera-selection.json`. A resolution request names
the expected camera to reject stale UI/CLI selections. Selection acknowledgment
is distinct from actual capture (`streaming`); device errors appear in `message`.
The corresponding YOLO tensors are 320, 480 and 640 respectively.
Images (`sensor_msgs/Image`, sensor QoS): `/rebotarm/camera/image_raw`,
`/rebotarm/apriltag/image`, `/rebotarm/yolo/image`.
Annotated previews also publish `sensor_msgs/CompressedImage` (JPEG, maximum
960 pixels wide) on `/rebotarm/apriltag/image/compressed` and
`/rebotarm/yolo/image/compressed`. The operator subscribes to these topics and
forwards their JPEG bytes through Go without re-encoding. Raw capture and
inference keep the selected full resolution; raw Image APIs remain available.
Results: `/rebotarm/apriltag/detections` (`AprilTagFrame`),
`/rebotarm/yolo/detections` (`ObjectDetectionFrame`).
`/rebotarm/yolo/status` is retained JSON in `std_msgs/String`.

Only one CameraStream opens the selected USB camera. Its raw pixels feed YOLO
and its AprilTag decoder uses the same source and timestamp. Selection stops
and joins the old stream before opening the new device; metadata-only V4L2
nodes are excluded. Selection is persisted under the user's state directory.
Switching requires a disabled/read-only physical control mode. A successful
selection acknowledges the selection; `streaming` confirms actual frames.
Unplugged devices and capture failures remain visible in the list/status.

Frames and results are discarded when their source or timestamp predates a
switch, or their age exceeds 0.8 seconds. Non-gripper cameras can be previewed
and detected, but their detections are not used for physical motion with the
gripper camera calibration. The original UGREEN by-id path at 640×480 retains its existing
gripper frame identity. Other resolutions have a separate identity and are not
used by motion consumers with the existing 640×480 calibration. Other cameras require separate extrinsic calibration
before motion integration.

## Go / Rust CLI

POST `/v1/operator` with the existing bearer token, or send one JSON line to
the existing `operator.sock` through `rt-system-bridge operator`:

```json
{"action":"camera_list"}
{"action":"camera_select","camera":"/dev/v4l/by-id/<capture-device>"}
{"action":"camera_resolutions"}
{"action":"camera_resolution","camera":"/dev/v4l/by-id/<capture-device>","resolution":"720p"}
{"action":"camera_frame"}
{"action":"state","includeImage":false}
{"action":"vision_state"}
{"action":"yolo_enable","enabled":true}
```

`state` additionally includes `vision` (selected, streaming, family, tagIds,
yolo status, objects). `tagIds` reports AprilTag 0 and 2; the ROS AprilTag topic
retains all decoded IDs for existing consumers. The current configured family
(default 25h9; also supports 36h11) is preserved. Generic YOLO11n COCO classes
do not identify AprilTag IDs. The model and license are bundled in `models/`.

Go's `vision_connect` starts `desktop-control.sh vision` through Rust and waits
for the list service. This starts only operator, camera and YOLO; it does not
enable motors. ROS calls have a 2.5 second response deadline. The frontend
starts vision after its initial arm connection attempt, even if arm feedback
failed, and places selection below the CAN selector.

Object results contain only `class_id=-1`, `label="object"`, confidence and box
geometry after class-agnostic NMS. The renderer receives a ROS-annotated JPEG
via Go: object boxes are red, AprilTag 0/2 outlines green, with no category or
confidence text. The AprilTag fallback image uses the same green outlines.
See model provenance and detection limitations in `models/README.md`.

`camera_frame` returns `{image, frameId}` from the latest fresh ROS image,
independently of 250 ms joint polling. The renderer keeps one frame request in
flight and displays the number of distinct images loaded in the past second
as FPS. It is display FPS, not camera nominal FPS or reciprocal inference
latency. YOLO's ROS status separately reports `inferenceSize` and smoothed
published-result `fps`. Legacy `state` includes its image by default; the new
renderer requests `includeImage:false` to avoid duplicate encoding/transfers.

## Camera angular view

`vision_state` and `state.vision` include nullable `view`, forwarded unchanged
through Go and available to Rust CLI. Its frame is `gripper_tcp`, forwardAxis
is `+X`, and source is `measured-focal-estimate`. Width/height are source pixels;
`horizontalFovDeg` / `verticalFovDeg` are optical angles, while
`leftBearingDeg` / `rightBearingDeg` project the middle image row onto TCP XY
(clockwise positive from TCP +X). The UI keeps TCP +X screen-up; it is not a
world-heading display. The camera mounting basis
comes from the same station configuration used by the approach geometry.

On 2026-12-10 the target selected the UGREEN by-id device (`0c45:2283`, generic
USB name `UGREEN Camera`), with V4L2 reporting MJPEG 640×480 at 30 fps. USB
identity does not establish its retail model or manufacturer FOV. Installed
`real-tag-params.yaml` records an effective 462 px focal length measured with
a 40 mm Tag at 500 mm: the centered pinhole estimate is approximately 69.4°
horizontal and 54.9° vertical. No full lens/hand-eye calibration file was found.
This estimate ignores lens distortion and assumes a centered principal point;
it is for visualization, not an obstacle-free or collision-safe workspace.

The view is only returned with a fresh image and matching configuration for
the existing UGREEN 640×480 source. Offline/stale frames, other cameras and
other resolutions return null rather than inheriting this estimate: different
capture modes may crop the sensor. Missing or invalid configured focal length
also suppresses it. No motion command or calibration write is involved.

`camera_view_set` accepts the expected `camera`, `resolution`, and
`horizontalFovDeg` (10–170). It persists per-source display overrides in
`camera-views.json` in the station state directory; returned source is
`manual-display` and vertical FOV is null. This does not change camera PnP
intrinsics, hand-eye calibration or the motion model. Known UGREEN mounting
bearing and offset are retained; for other manually configured sources the
display assumes alignment with the tool. `originXmm` / `originYmm` represent
the camera offset on the tool-relative map. The map has ±500 mm display limits,
which are not a sensor range or a motion workspace limit.

AprilTag location preview/edit/confirm and MySQL persistence are documented in
[Location API](LOCATION_API.md).
