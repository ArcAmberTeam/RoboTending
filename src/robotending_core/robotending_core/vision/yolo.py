"""CPU YOLO11 ONNX inference. Accepts BGR pixels; has no ROS or motor dependency."""

import json
import cv2
import numpy as np


class YoloDetector:
    def __init__(self, model, names, *, network=None, confidence=.35, size=640):
        self.network = network if network is not None else cv2.dnn.readNetFromONNX(str(model))
        self.names = json.loads(names.read_text())
        self.confidence = confidence
        if size not in (320, 480, 640): raise ValueError("Unsupported inference size")
        self.size = size

    def detect(self, image):
        height, width = image.shape[:2]
        scale = min(self.size / width, self.size / height)
        resized = cv2.resize(image, (round(width * scale), round(height * scale)))
        left, top = (self.size - resized.shape[1]) // 2, (self.size - resized.shape[0]) // 2
        canvas = np.full((self.size, self.size, 3), 114, dtype=np.uint8)
        canvas[top:top + resized.shape[0], left:left + resized.shape[1]] = resized
        self.network.setInput(cv2.dnn.blobFromImage(canvas, 1 / 255., (self.size, self.size), swapRB=True))
        output = np.asarray(self.network.forward())
        if output.ndim != 3 or output.shape[0] != 1 or output.shape[1] != 4 + len(self.names):
            raise ValueError("Expected YOLO11 detect ONNX output [1, 4 + classes, anchors]")
        predictions = output[0].T
        # Collapse the pretrained scores before NMS; no semantic class leaves this module.
        scores = predictions[:, 4:].max(axis=1)
        valid = np.isfinite(predictions).all(axis=1) & (scores >= self.confidence)
        boxes, confidences = [], []
        for item, score in zip(predictions[valid], scores[valid]):
            x, y, w, h = map(float, item[:4])
            x1, y1 = max(0., (x - w / 2 - left) / scale), max(0., (y - h / 2 - top) / scale)
            x2, y2 = min(float(width), (x + w / 2 - left) / scale), min(float(height), (y + h / 2 - top) / scale)
            if x2 > x1 and y2 > y1:
                boxes.append([x1, y1, x2 - x1, y2 - y1]); confidences.append(float(score))
        result = []
        keep = cv2.dnn.NMSBoxes(boxes, confidences, self.confidence, .45)
        for index in np.asarray(keep).flatten():
            i = int(index)
            x, y, w, h = boxes[i]
            result.append(dict(class_id=-1, label="object", confidence=confidences[i], x=x, y=y, width=w, height=h))
        return sorted(result, key=lambda item: -item["confidence"])[:100]
