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
| `/rebotarm/yolo/enable` | `std_srvs/srv/SetBool` | data → success, message |

`/rebotarm/camera/selected` is a retained `std_msgs/String` device path.
Images (`sensor_msgs/Image`, sensor QoS): `/rebotarm/camera/image_raw`,
`/rebotarm/apriltag/image`, `/rebotarm/yolo/image`.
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
gripper camera calibration. The original UGREEN by-id path retains its existing
gripper frame identity. Other cameras require separate extrinsic calibration
before motion integration.

## Go / Rust CLI

POST `/v1/operator` with the existing bearer token, or send one JSON line to
the existing `operator.sock` through `rt-system-bridge operator`:

```json
{"action":"camera_list"}
{"action":"camera_select","camera":"/dev/v4l/by-id/<capture-device>"}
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
