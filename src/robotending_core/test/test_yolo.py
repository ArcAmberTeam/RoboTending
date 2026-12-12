import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
from robotending_core.vision.yolo import YoloDetector
from robotending_core.vision.annotation import annotate
from robotending_core.vision.vision_camera import create_detector, detect_apriltags_detailed


class VisionTest(unittest.TestCase):
    def test_decode_unletterboxes_and_merges_classes_as_objects(self):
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
        self.assertEqual([x["label"] for x in output], ["object"])
        self.assertEqual(output[0]["class_id"], -1)
        self.assertEqual((output[0]["x"], output[0]["y"], output[0]["width"], output[0]["height"]), (220., 110., 200., 100.))

    def test_apriltag_zero_and_two_are_decoded_without_yolo(self):
        for family, dictionary_id in (("25h9", cv2.aruco.DICT_APRILTAG_25h9), ("36h11", cv2.aruco.DICT_APRILTAG_36h11)):
            pixels = np.full((300, 600), 255, np.uint8)
            dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
            for x, tag in ((40, 0), (340, 2)):
                pixels[50:250, x:x+200] = cv2.aruco.generateImageMarker(dictionary, tag, 200)
            result = detect_apriltags_detailed(cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR), create_detector(family), family=family)
            self.assertEqual([x["id"] for x in result["tags"]], [0, 2])


    def test_annotation_is_only_red_objects_and_green_target_tags(self):
        original = np.zeros((100, 100, 3), np.uint8)
        image = annotate(original, [{"x": 5, "y": 5, "width": 20, "height": 20}],
            [{"id": 2, "corners": [(50, 50), (80, 50), (80, 80), (50, 80)]}])
        self.assertEqual(image[5, 15].tolist(), [0, 0, 255])
        self.assertEqual(image[50, 60].tolist(), [0, 255, 0])
        self.assertEqual(int(original.sum()), 0)
        with patch("cv2.putText", wraps=cv2.putText) as labels:
            annotate(np.zeros((480, 640, 3), np.uint8),
                [{"x": 5, "y": 5, "width": 20, "height": 20, "label": "person"}],
                [{"id": i, "corners": [(580, y), (620, y), (620, y+40), (580, y+40)]}
                 for i, y in [(0, 2), (2, 430), (3, 200)]])
        self.assertEqual([call.args[1] for call in labels.call_args_list],
                         ["AprilTag 0", "AprilTag 0", "AprilTag 2", "AprilTag 2"])
        for call in labels.call_args_list:
            width, height = cv2.getTextSize(call.args[1], cv2.FONT_HERSHEY_SIMPLEX, .5, 1)[0]
            x, y = call.args[2]
            self.assertTrue(0 <= x <= 640-width and height <= y < 480)

    def test_inference_size_changes_the_actual_input_tensor(self):
        network = Mock()
        network.forward.return_value = np.zeros((1, 5, 1), np.float32)
        with tempfile.TemporaryDirectory() as directory:
            names = Path(directory) / "names.json"
            names.write_text('{"0": "person"}')
            for size in (320, 480, 640):
                self.assertEqual(YoloDetector(None, names, network=network, size=size).detect(np.zeros((480, 640, 3), np.uint8)), [])
                self.assertEqual(network.setInput.call_args.args[0].shape, (1, 3, size, size))
