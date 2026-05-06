import unittest

from a1_boundary.margin import CaptureMarginGate, capture_margin, robust_margin


class MarginTests(unittest.TestCase):
    def test_capture_margin_is_jmax_minus_abs_impulse(self):
        self.assertEqual(capture_margin(6.0, -2.5), 3.5)
        self.assertEqual(robust_margin(6.0, 2.5, 0.5), 3.0)

    def test_hysteresis_gate_bounds_and_thresholds(self):
        gate = CaptureMarginGate(delta_on=1.0, delta_off=1.3)
        self.assertEqual(gate.update(2.0), 0.0)
        self.assertEqual(gate.update(0.5), 1.0)
        mid = gate.update(1.15)
        self.assertGreater(mid, 0.0)
        self.assertLess(mid, 1.0)
        self.assertGreaterEqual(mid, 0.0)
        self.assertLessEqual(mid, 1.0)


if __name__ == "__main__":
    unittest.main()

