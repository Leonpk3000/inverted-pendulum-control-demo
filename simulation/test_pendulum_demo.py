import unittest

import numpy as np

from pendulum_demo import simulate


class PendulumDemoTests(unittest.TestCase):
    def test_local_stability_and_observer(self):
        _, states, estimates, torque, _, metrics = simulate()
        self.assertGreater(metrics["open_loop_spectral_radius"], 1.0)
        self.assertLess(metrics["closed_loop_spectral_radius"], 1.0)
        self.assertLess(metrics["observer_error_spectral_radius"], 1.0)
        self.assertTrue(np.all(np.isfinite(states)))
        self.assertTrue(np.all(np.isfinite(estimates)))
        self.assertLessEqual(np.max(np.abs(torque)), 1.2)
        self.assertLess(metrics["final_second_pendulum_rms_deg"], 0.5)


if __name__ == "__main__":
    unittest.main()
