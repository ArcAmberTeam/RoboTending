"""Render category-free objects and decoded AprilTags; no camera or ROS I/O."""

import cv2
import numpy as np


def annotate(image, objects, tags):
    pixels = image.copy()
    for item in objects:
        x, y, w, h = (round(item[key]) for key in ("x", "y", "width", "height"))
        cv2.rectangle(pixels, (x, y), (x + w, y + h), (0, 0, 255), 2)
    for tag in tags:
        if tag["id"] not in (0, 2): continue
        points = np.array(tag["corners"], dtype=np.int32)
        cv2.polylines(pixels, [points], True, (0, 255, 0), 2)
        label = f"AprilTag {tag['id']}"
        size, baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .5, 1)
        x = max(0, min(int(points[:, 0].min()), pixels.shape[1]-size[0]-2))
        top = int(points[:, 1].min())
        y = top-6 if top >= size[1]+8 else int(points[:, 1].max())+size[1]+6
        y = max(size[1]+1, min(y, pixels.shape[0]-baseline-1))
        cv2.putText(pixels, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(pixels, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 0), 1, cv2.LINE_AA)
    return pixels


def jpeg_preview(pixels):
    height, width = pixels.shape[:2]
    scale = min(1., 960 / width)
    if scale < 1:
        pixels = cv2.resize(pixels, (round(width * scale), round(height * scale)))
    success, data = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not success: raise ValueError("Cannot encode camera preview")
    return data.tobytes()
