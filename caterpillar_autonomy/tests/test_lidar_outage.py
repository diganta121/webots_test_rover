"""A LiDAR dropout is named from the sensor board's counters (rover 2026-12-28: dozens of them, cause not recorded).
python -m unittest tests.test_lidar_outage"""
import unittest

import tests  # noqa: F401
from autonomy.config import load_config
from autonomy.delta2c import Delta2CStream


def stat(good, speed, bad, age):
    return f"STAT,{good},{speed},{bad},0,5.80,{age}"


class OutageTests(unittest.TestCase):
    def run_lines(self, *lines):
        s = Delta2CStream(load_config(profile="hardware"))
        for k, line in enumerate(lines):
            s.feed_line(line, now=2.0 * k)
        return s.outages

    def test_each_cause_is_named_once(self):
        for second, word in ((stat(100, 40, 0, 1800), "not at speed"), (stat(100, 0, 9, 1800), "garbled"),
                             (stat(100, 0, 0, 1800), "nothing at all")):
            out = self.run_lines(stat(100, 0, 0, 3), second, second)
            self.assertEqual(len(out), 1, out)
            self.assertIn(word, out[0])

    def test_healthy_says_nothing(self):
        self.assertEqual(self.run_lines(stat(100, 7248, 0, 2), stat(460, 7248, 0, 4)), [])


if __name__ == "__main__":
    unittest.main()
