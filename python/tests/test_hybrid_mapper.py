import unittest

from controllers import HybridStanceSwingMapper


class HybridMapperTests(unittest.TestCase):
    def test_stance_gets_grf_and_next_swing_gets_foothold(self):
        mapper = HybridStanceSwingMapper()
        group_commands = {
            "L": {"foot_offset": 0.03, "touchdown_advance": -0.01, "lambda_z": 0.10, "f_y": 0.02},
            "R": {"foot_offset": -0.03, "touchdown_advance": 0.01, "lambda_z": -0.10, "f_y": -0.02},
        }
        leg_commands, sequence = mapper.map_commands(0.25, group_commands, alpha=1.0)
        self.assertIn("stance=FL+RR", sequence)
        self.assertAlmostEqual(leg_commands["FL"]["lambda_z_bias"], 0.10)
        self.assertAlmostEqual(leg_commands["RR"]["lambda_z_bias"], -0.10)
        self.assertAlmostEqual(leg_commands["RL"]["foot_offset_y"], 0.03)
        self.assertAlmostEqual(leg_commands["FR"]["foot_offset_y"], -0.03)
        self.assertAlmostEqual(leg_commands["FL"]["foot_offset_y"], 0.0)
        self.assertAlmostEqual(leg_commands["RL"]["lambda_z_bias"], 0.0)


if __name__ == "__main__":
    unittest.main()

