import unittest

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

if cv2 is not None:
    from vision_camera import detect_apriltags
from visual_servo import TagMeasurement


@unittest.skipIf(cv2 is None, "OpenCV is required for synthetic AprilTag detection")
class VisionCameraTests(unittest.TestCase):
    def test_tilted_tag_center_is_the_projected_square_center(self):
        from vision_camera import _quad_measurements

        quad = np.array(((100, 100), (200, 100), (180, 200), (120, 200)))
        measurement = _quad_measurements(quad, 640, 480)
        np.testing.assert_allclose(measurement["center"], (150.0, 162.5))

    def test_intact_right_edge_tag_is_usable_but_clipped_tag_is_not(self):
        from vision_camera import create_detector, detect_apriltags_detailed

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)
        marker = cv2.cvtColor(cv2.aruco.generateImageMarker(dictionary, 0, 55), cv2.COLOR_GRAY2BGR)
        detector = create_detector("25h9")
        intact = np.full((480, 640, 3), 255, dtype=np.uint8)
        intact[200:255, 584:639] = marker
        result = detect_apriltags_detailed(intact, detector, target_id=0, family="25h9")
        self.assertEqual([tag["id"] for tag in result["tags"]], [0])

        clipped = np.full_like(intact, 255)
        clipped[200:255, 591:] = marker[:, :49]
        result = detect_apriltags_detailed(clipped, detector, target_id=0, family="25h9")
        self.assertEqual(result["tags"], [])

    def test_generated_tag_produces_id_center_and_size(self):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        detector = cv2.aruco.ArucoDetector(dictionary)
        marker = cv2.aruco.generateImageMarker(dictionary, 23, 160)
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        frame[100:260, 380:540] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)

        annotated, ids, tags = detect_apriltags(frame, detector, target_id=23)

        self.assertEqual(ids, [23])
        self.assertEqual(len(tags), 1)
        tag = tags[0]
        self.assertEqual(tag["id"], 23)
        self.assertAlmostEqual(tag["center"][0], 460.0, delta=2.0)
        self.assertAlmostEqual(tag["center"][1], 180.0, delta=2.0)
        self.assertGreater(tag["size_px"], 120.0)
        self.assertLess(tag["size_px"], 170.0)
        self.assertEqual(len(tag["corners"]), 4)
        self.assertTrue(all(len(point) == 2 for point in tag["corners"]))
        measurement = TagMeasurement.from_dict({**tag, "timestamp": 1.0})
        self.assertEqual(measurement.image_width, 640)
        self.assertEqual(len(measurement.corners), 4)
        self.assertAlmostEqual(measurement.center_x, 460.0, delta=2.0)
        self.assertEqual(annotated.shape, frame.shape)

    def test_generated_25h9_preserves_family_and_validates_id_range(self):
        from vision_camera import create_detector, detect_apriltags_detailed

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)
        marker = cv2.aruco.generateImageMarker(dictionary, 0, 160)
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        frame[100:260, 200:360] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        result = detect_apriltags_detailed(frame, create_detector("25h9"), target_id=0, family="25h9")
        self.assertEqual(result["ids"], [0])
        self.assertEqual(result["tags"][0]["family"], "25h9")
        measurement = TagMeasurement.from_dict({**result["tags"][0], "timestamp": 1.0})
        self.assertEqual(measurement.family, "25h9")
        with self.assertRaises(ValueError):
            TagMeasurement.from_dict({**result["tags"][0], "id": 35, "timestamp": 1.0})

    def test_rejected_quad_is_not_published_or_annotated(self):
        from vision_camera import detect_apriltags_detailed

        class RejectingDetector:
            def detectMarkers(self, _gray):
                rejected = [np.array([[[120, 100], [240, 100], [240, 220], [120, 220]]], dtype=np.float32)]
                return (), None, rejected

        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        frame[100:220, 120:240] = 0
        result = detect_apriltags_detailed(frame, RejectingDetector(), family="36h11")
        self.assertEqual(result["ids"], [])
        self.assertEqual(result["tags"], [])
        self.assertNotIn("candidates", result)
        self.assertGreater(result["quality"]["contrast"], 0.0)
        np.testing.assert_array_equal(result["frame"][100:220, 120:240], frame[100:220, 120:240])

    def test_current_printed_tag_is_25h9_id_zero(self):
        from pathlib import Path
        from vision_camera import create_detector, detect_apriltags_detailed

        path = Path(__file__).parent / "fixtures" / "current-tag-25h9.png"
        if not path.is_file():
            self.skipTest("Real camera diagnostic fixture not available")
        frame = cv2.imread(str(path))
        detected = detect_apriltags_detailed(frame, create_detector("25h9"), 0, "25h9")
        self.assertEqual(detected["ids"], [0])
        wrong_family = detect_apriltags_detailed(frame, create_detector("36h11"), 0, "36h11")
        self.assertEqual(wrong_family["ids"], [])
        self.assertEqual(wrong_family["tags"], [])

    def test_stream_requests_thirty_fps_without_real_camera(self):
        from unittest.mock import patch

        from vision_camera import CameraStream

        stream = CameraStream("/dev/fake-camera", target_id=0)
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)

        class FakeCapture:
            def __init__(self):
                self.settings = []
                self.released = False

            def isOpened(self):
                return True

            def set(self, prop, value):
                self.settings.append((prop, value))
                return True

            def read(self):
                stream._stop_requested.set()
                return True, frame

            def release(self):
                self.released = True

        capture = FakeCapture()
        with (
            patch("vision_camera.os.path.exists", return_value=True),
            patch("vision_camera.os.access", return_value=True),
            patch("vision_camera.cv2.VideoCapture", return_value=capture),
            patch("vision_camera.time.monotonic", side_effect=[100.0, 100.4, 100.4, 101.2]),
        ):
            stream._run()
        self.assertIn((cv2.CAP_PROP_FPS, 30.0), capture.settings)
        self.assertTrue(capture.released)
        self.assertFalse(stream.frames.empty())
        published = stream.frames.get_nowait()
        self.assertEqual(published["sequence"], 1)
        self.assertEqual(published["fps"], 0.0)
        self.assertGreaterEqual(published["capture_ms"], 0.0)
        self.assertGreaterEqual(published["detect_ms"], 0.0)
        self.assertLess(published["capture_ms"], 650.0)
        self.assertAlmostEqual(published["detect_ms"], 800.0)
        # Read and detection latency must count toward the controller watchdog.
        self.assertEqual(published["timestamp"], 100.0)

    def test_empty_frame_has_no_target_measurement(self):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        detector = cv2.aruco.ArucoDetector(dictionary)
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        _annotated, ids, tags = detect_apriltags(frame, detector, target_id=0)
        self.assertEqual(ids, [])
        self.assertEqual(tags, [])

    def test_invalid_decoded_geometry_does_not_discard_other_tags(self):
        from vision_camera import detect_apriltags_detailed

        class Detector:
            def detectMarkers(self, _gray):
                invalid = np.array([[[10, 10], [12, 10], [12, 12], [10, 12]]], dtype=np.float32)
                valid = np.array([[[120, 100], [240, 100], [240, 220], [120, 220]]], dtype=np.float32)
                return (invalid, valid), np.array([[1], [2]], dtype=np.int32), ()

        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        result = detect_apriltags_detailed(frame, Detector(), target_id=2)
        self.assertEqual(result["ids"], [1, 2])
        self.assertEqual([tag["id"] for tag in result["tags"]], [2])


if __name__ == "__main__":
    unittest.main()
