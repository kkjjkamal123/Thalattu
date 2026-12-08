"""Run: python3 -m unittest discover tools"""
import math
import os
import tempfile
import unittest

import compare_swings as cs


def fake_phyphox(path, period, peak, seconds=40, decay=0.0):
    with open(path, "w") as f:
        f.write('"Time (s)","Gyroscope x (rad/s)","Gyroscope y (rad/s)","Gyroscope z (rad/s)","Absolute (rad/s)"\n')
        for i in range(int(seconds * 100)):
            t = i / 100
            a = peak * math.exp(-decay * t)
            y = a * math.sin(2 * math.pi * t / period)
            f.write(f"{t},{0.01 * math.sin(t)},{y},0.0,{abs(y)}\n")


class CompareSwings(unittest.TestCase):
    def test_tells_two_people_apart(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = os.path.join(d, "a.csv"), os.path.join(d, "b.csv")
            fake_phyphox(a, period=1.2, peak=1.0)
            fake_phyphox(b, period=0.8, peak=0.5, decay=0.03)
            ta, va, axis = cs.load(a)
            self.assertIn("y", axis)  # picks the swinging axis, ignores "Absolute"
            sa = cs.summary(cs.cycles(ta, va))
            sb = cs.summary(cs.cycles(*cs.load(b)[:2]))
            self.assertAlmostEqual(sa["period_s"], 1.2, places=1)
            self.assertAlmostEqual(sb["period_s"], 0.8, places=1)
            self.assertAlmostEqual(sa["peak"], 1.0, places=1)
            self.assertLess(sa["winddown_pct"], 5)
            self.assertGreater(sb["winddown_pct"], 50)

            cwd = os.getcwd()
            os.chdir(d)
            try:
                cs.main([f"A={a}", f"B={b}"])
                self.assertTrue(cs.Path("swings.svg").read_text().startswith("<svg"))
            finally:
                os.chdir(cwd)


if __name__ == "__main__":
    unittest.main()
