import importlib
import unittest


RecoveryClassifier = importlib.import_module("a1_experiments.recovery判定").RecoveryClassifier


class RecoveryClassifierTests(unittest.TestCase):
    def test_safety_failure_is_not_recovered(self):
        clf = RecoveryClassifier()
        status, reason = clf.classify({"safety_status": "violation", "failure_reason": "roll_limit"})
        self.assertEqual(status, "failed_safety")
        self.assertEqual(reason, "roll_limit")

    def test_recovered_when_all_limits_ok(self):
        clf = RecoveryClassifier()
        status, reason = clf.classify(
            {
                "safety_status": "ok",
                "body_height_min": 0.25,
                "roll_peak": 0.1,
                "pitch_peak": 0.1,
                "yaw_drift_max": 0.1,
                "lateral_deviation_max": 0.1,
                "gait_continues": True,
                "settled_time": 1.0,
            }
        )
        self.assertEqual(status, "recovered")
        self.assertEqual(reason, "none")


if __name__ == "__main__":
    unittest.main()

