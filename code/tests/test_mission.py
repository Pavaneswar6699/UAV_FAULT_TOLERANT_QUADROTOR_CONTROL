"""Mission paths: both start and end above the take-off point, the circle is flown without stops."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ftqc.mission import Mission, path_waypoints  # noqa: E402


class TestPaths(unittest.TestCase):
    def test_paths_close_at_takeoff(self):
        for name in ("square", "circle"):
            waypoints, _ = path_waypoints(name, (1.0, 2.0, 0.0), 0.5)
            np.testing.assert_allclose(waypoints[-1], (1.0, 2.0, 0.5), atol=1e-9)

    def test_circle_on_radius_and_smooth(self):
        waypoints, stop = path_waypoints("circle", (0.0, 0.0, 0.0), 0.6)
        r = [np.hypot(x - 0.25, y) for x, y, _ in waypoints]
        np.testing.assert_allclose(r, 0.25, atol=1e-9)
        self.assertEqual(stop, 0.0)
        m = Mission(np.zeros(3), waypoints=waypoints, waypoint_hold=stop)
        holds = [s for s in m.segments if np.allclose(s[2], s[3])]
        self.assertEqual(len(holds), 2)          # only after take-off and at the end

    def test_reference_stays_on_circle(self):
        waypoints, stop = path_waypoints("circle", (0.0, 0.0, 0.0), 0.6)
        m = Mission(np.zeros(3), waypoints=waypoints, waypoint_hold=stop)
        t0, t1 = m.waypoint_times[1], m.waypoint_times[-1]
        for t in np.linspace(t0, t1, 50):
            p, phase = m.point(t)
            self.assertEqual(phase, "mission")
            self.assertLess(abs(np.hypot(p[0] - 0.25, p[1]) - 0.25), 0.01)   # 12-gon: within 1 cm


if __name__ == "__main__":
    unittest.main()
