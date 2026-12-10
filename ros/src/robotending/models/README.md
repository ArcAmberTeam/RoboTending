# YOLO11n detector

Bundled ONNX weights avoid network downloads when a camera is selected.

- Source: https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo11n.pt
- Exporter: Ultralytics 8.4.231, PyTorch 2.8.0, ONNX 1.19.1.
- Export: `YOLO("yolo11n.pt").export(format="onnx", imgsz=640, opset=12, dynamic=False, simplify=False)`.
- ONNX SHA-256: `9e182e2c4d22e92b701780b12be8fac6ce7a4b454b58726021b20318e0bf3477`.
- License: AGPL-3.0, included as `LICENSE-AGPL-3.0.txt`.
- Input: RGB float32 1×3×640×640, letterboxed and divided by 255.
- Output: 1×84×8400 (80 COCO classes); names extracted from ONNX metadata.

This model detects generic objects. AprilTag IDs 0 and 2 are decoded by the
AprilTag node, independently of YOLO classes, from the same selected camera.
