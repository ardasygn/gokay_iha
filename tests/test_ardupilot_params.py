import unittest

from scripts.verify_ardupilot_params import (
    FAILSAFE_DOC,
    PARAM_FILE,
    parse_doc_param_tables,
    parse_param_file,
    verify_all,
)


class TestArdupilotParamsAndCompliance(unittest.TestCase):
    def test_param_and_doc_exact_parity(self) -> None:
        errors = verify_all()
        self.assertEqual(errors, [], f"Validation errors: {errors}")

    def test_quadcopter_and_12s8p_bom_values(self) -> None:
        params = parse_param_file(PARAM_FILE)
        doc_params = parse_doc_param_tables(FAILSAFE_DOC)
        self.assertEqual(params, doc_params)
        self.assertEqual(params["FRAME_CLASS"], 1.0)
        self.assertEqual(params["FRAME_TYPE"], 1.0)
        self.assertEqual(params["BATT_CAPACITY"], 22400.0)
        self.assertEqual(params["BATT_LOW_VOLT"], 43.2)
        self.assertEqual(params["BATT_CRT_VOLT"], 41.4)
        self.assertEqual(params["FENCE_RADIUS"], 120.0)
        self.assertEqual(params["FENCE_ALT_MAX"], 45.0)
        self.assertEqual(params["SERVO9_TRIM"], 1100.0)


if __name__ == "__main__":
    unittest.main()
