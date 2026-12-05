"""AprilTag family metadata shared by detection and measurement validation.

Keep this module independent of OpenCV so control-side validation can run
without importing the camera stack.
"""

TAG_FAMILY_MAX_IDS = {"36h11": 586, "25h9": 34}
