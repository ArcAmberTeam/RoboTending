import unittest

from auto_tasks import (
    APRILTAG_36H11_MAX_ID,
    TASK_STAGES,
    new_command_id,
    validate_request,
)


class AutoTaskTests(unittest.TestCase):
    def test_valid_pick_request_is_normalized(self):
        request = validate_request(
            "取料", " fixture_A ", " 0 ", " cnc_fixture_01 ", "AUTO-TEST-0001"
        )
        self.assertEqual(request.action, "PICK_FIXTURE")
        self.assertEqual(request.fixture_id, "fixture_A")
        self.assertEqual(request.tag_id, 0)
        self.assertEqual(request.station_id, "cnc_fixture_01")

    def test_deliver_request_uses_distinct_cnc_clamp_sequence(self):
        request = validate_request(
            "送料", "fixture_A", APRILTAG_36H11_MAX_ID, "cnc_fixture_01", "AUTO-TEST-0002"
        )
        self.assertEqual(request.action, "DELIVER_FIXTURE")
        stage_keys = [key for key, _title in TASK_STAGES[request.action]]
        self.assertLess(stage_keys.index("cnc"), stage_keys.index("hold"))
        self.assertLess(stage_keys.index("hold"), stage_keys.index("retreat"))

    def test_invalid_or_unknown_task_inputs_are_rejected(self):
        cases = (
            ("未知", "fixture_A", "0", "cnc_fixture_01", "AUTO-TEST-0003"),
            ("取料", "unknown_fixture", "0", "cnc_fixture_01", "AUTO-TEST-0003"),
            ("取料", "fixture_A", "not-an-int", "cnc_fixture_01", "AUTO-TEST-0003"),
            ("取料", "fixture_A", "-1", "cnc_fixture_01", "AUTO-TEST-0003"),
            ("取料", "fixture_A", "587", "cnc_fixture_01", "AUTO-TEST-0003"),
            ("取料", "fixture_A", "0", "unknown_station", "AUTO-TEST-0003"),
            ("取料", "fixture_A", "0", "cnc_fixture_01", "bad id"),
        )
        for case in cases:
            with self.subTest(case=case), self.assertRaises(ValueError):
                validate_request(*case)

    def test_new_command_ids_are_valid_and_unique(self):
        first = new_command_id()
        second = new_command_id()
        self.assertNotEqual(first, second)
        for command_id in (first, second):
            request = validate_request(
                "取料", "fixture_A", "0", "cnc_fixture_01", command_id
            )
            self.assertEqual(request.command_id, command_id)


if __name__ == "__main__":
    unittest.main()
