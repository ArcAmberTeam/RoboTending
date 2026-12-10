import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

import cv2
import numpy as np
from robotending_core.vision.yolo import YoloDetector
from robotending_core.vision.vision_camera import create_detector, detect_apriltags_detailed


class VisionTest(unittest.TestCase):
    def test_decode_unletterboxes_and_applies_nms_per_class(self):
        network = Mock()
        network.forward.return_value = np.array([[
            [320, 320, 320, 320, 0], [320, 320, 320, 320, 0],
            [200, 200, 200, 200, 0], [100, 100, 100, 100, 0],
            [.9, .8, .1, .1, np.nan], [.1, .1, .95, .1, 0],
        ]], dtype=np.float32)
        with tempfile.TemporaryDirectory() as directory:
            names = Path(directory) / "names.json"
            names.write_text(json.dumps({"0": "person", "1": "cup"}))
            output = YoloDetector(None, names, network=network).detect(np.zeros((320, 640, 3), np.uint8))
        self.assertEqual([x["label"] for x in output], ["cup", "person"])
        self.assertEqual((output[0]["x"], output[0]["y"], output[0]["width"], output[0]["height"]), (220., 110., 200., 100.))

    def test_apriltag_zero_and_two_are_decoded_without_yolo(self):
        for family, dictionary_id in (("25h9", cv2.aruco.DICT_APRILTAG_25h9), ("36h11", cv2.aruco.DICT_APRILTAG_36h11)):
            pixels = np.full((300, 600), 255, np.uint8)
            dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
            for x, tag in ((40, 0), (340, 2)):
                pixels[50:250, x:x+200] = cv2.aruco.generateImageMarker(dictionary, tag, 200)
            result = detect_apriltags_detailed(cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR), create_detector(family), family=family)
            self.assertEqual([x["id"] for x in result["tags"]], [0, 2])

