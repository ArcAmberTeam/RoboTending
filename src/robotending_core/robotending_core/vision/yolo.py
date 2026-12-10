"""CPU YOLO11 ONNX inference. Accepts BGR pixels; has no ROS or motor dependency."""

import json
import cv2
import numpy as np


class YoloDetector:
    def __init__(self, model, names, *, network=None, confidence=.35):
        self.network = network if network is not None else cv2.dnn.readNetFromONNX(str(model))
        self.names = json.loads(names.read_text())
        self.confidence = confidence

    def detect(self, image):
        height, width = image.shape[:2]
        scale = min(640 / width, 640 / height)
        resized = cv2.resize(image, (round(width * scale), round(height * scale)))
        left, top = (640 - resized.shape[1]) // 2, (640 - resized.shape[0]) // 2
        canvas = np.full((640, 640, 3), 114, dtype=np.uint8)
        canvas[top:top + resized.shape[0], left:left + resized.shape[1]] = resized
        self.network.setInput(cv2.dnn.blobFromImage(canvas, 1 / 255., (640, 640), swapRB=True))
        output = np.asarray(self.network.forward())
        if output.ndim != 3 or output.shape[0] != 1 or output.shape[1] != 4 + len(self.names):
            raise ValueError("Expected YOLO11 detect ONNX output [1, 4 + classes, anchors]")
        predictions = output[0].T
        classes = predictions[:, 4:].argmax(axis=1)
        scores = predictions[np.arange(len(predictions)), classes + 4]
        valid = np.isfinite(predictions).all(axis=1) & (scores >= self.confidence)
        boxes, labels, confidences = [], [], []
        for item, label, score in zip(predictions[valid], classes[valid], scores[valid]):
            x, y, w, h = map(float, item[:4])
            x1, y1 = max(0., (x - w / 2 - left) / scale), max(0., (y - h / 2 - top) / scale)
            x2, y2 = min(float(width), (x + w / 2 - left) / scale), min(float(height), (y + h / 2 - top) / scale)
            if x2 > x1 and y2 > y1:
                boxes.append([x1, y1, x2 - x1, y2 - y1]); labels.append(int(label)); confidences.append(float(score))
        result = []
        for label in sorted(set(labels)):
            indices = [i for i, value in enumerate(labels) if value == label]
            keep = cv2.dnn.NMSBoxes([boxes[i] for i in indices], [confidences[i] for i in indices], self.confidence, .45)
            for index in np.asarray(keep).flatten():
                i = indices[int(index)]
                x, y, w, h = boxes[i]
                result.append(dict(class_id=label, label=self.names[str(label)], confidence=confidences[i], x=x, y=y, width=w, height=h))
        return sorted(result, key=lambda item: -item["confidence"])[:100]
