# YOLO11n detector

Bundled ONNX weights avoid network downloads when a camera is selected.

- Source: https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo11n.pt
- Exporter: Ultralytics 8.4.231, PyTorch 2.8.0, ONNX 1.19.1.
- Export: `YOLO("yolo11n.pt").export(format="onnx", imgsz=640, opset=12, dynamic=False, simplify=False)`.
- ONNX SHA-256: `9e182e2c4d22e92b701780b12be8fac6ce7a4b454b58726021b20318e0bf3477`.
- License: AGPL-3.0, included as `LICENSE-AGPL-3.0.txt`.
- Input: RGB float32 1×3×640×640, letterboxed and divided by 255.
- Output: 1×84×8400 (80 COCO classes); names extracted from ONNX metadata.

Capture profiles use fixed ONNX tensors: 480p → 320, 720p → 480, 1080p → 640.
The additional exports use the same weights, exporter and options, with `imgsz`
set to 320 or 480; static tensors keep OpenCV DNN compatibility.

 AprilTag IDs 0 and 2 are decoded by the
AprilTag node, independently of YOLO classes, from the same selected camera.

- `yolo11n-320.onnx` SHA-256: `2d3b57804b0326f838ca6d03a2e9b0b35fde6ed36cc9fd07e9ece56a8c4b3502`.

- `yolo11n-480.onnx` SHA-256: `6996c4a9959c2c9e40a3e43015a670c450c78cb0b010e46994b929e294d31a23`.

The pretrained network still has COCO class scores internally. The application
collapses their maximum into one object confidence before class-agnostic NMS;
its public results always use `class_id=-1`, `label="object"`. No semantic
category is displayed or exposed. This is not a newly trained class-free model
and does not guarantee detection of unknown objects or every obstacle. Smaller
inference tensors trade small-object recall for throughput.
