import unittest

from auto_tasks import resolve_precheck_override


class PrecheckOverrideTests(unittest.TestCase):
    def test_developer_off_ignores_saved_override(self):
        result = resolve_precheck_override("未配置", "原始说明", "强制通过", False)
        self.assertEqual(result, ("未配置", "原始说明", False))

    def test_force_pass_retains_original_result_in_detail(self):
        status, detail, overridden = resolve_precheck_override(
            "未配置", "尚未标定", "强制通过", True
        )
        self.assertEqual(status, "通过")
        self.assertTrue(overridden)
        self.assertIn("原结果：未配置 · 尚未标定", detail)

    def test_force_fail_and_unknown_mode(self):
        status, _detail, overridden = resolve_precheck_override(
            "通过", "实时目标正常", "强制失败", True
        )
        self.assertEqual(status, "失败")
        self.assertTrue(overridden)
        with self.assertRaises(ValueError):
            resolve_precheck_override("通过", "", "未知", True)


if __name__ == "__main__":
    unittest.main()
