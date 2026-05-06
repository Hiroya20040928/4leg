import math
import unittest

import numpy as np

from a1_boundary.surrogate import LogisticBoundarySurrogate, logistic_feature_vector, phase_features


class SurrogateTests(unittest.TestCase):
    def test_phase_features_are_periodic(self):
        s0, c0 = phase_features(0.0)
        s1, c1 = phase_features(1.0)
        self.assertAlmostEqual(s0, s1, places=12)
        self.assertAlmostEqual(c0, c1, places=12)
        features = logistic_feature_vector(2.0, 0.1, 0.2, 0.3, 0.25)
        self.assertEqual(features.shape, (9,))
        self.assertAlmostEqual(features[5], 1.0, places=12)

    def test_j50_j95_are_returned(self):
        model = LogisticBoundarySurrogate(coefficients=np.array([4.0, -0.8, 0, 0, 0, 0, 0, 0, 0], dtype=float))
        self.assertAlmostEqual(model.j50(0.0), 5.0, places=6)
        self.assertGreater(model.j95(0.0), 0.0)
        self.assertLess(model.j95(0.0), model.j50(0.0))
        p = model.predict_recovery_probability(5.0, 0.0)
        self.assertAlmostEqual(p, 0.5, places=6)


if __name__ == "__main__":
    unittest.main()

