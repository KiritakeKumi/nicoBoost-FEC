# SPDX-License-Identifier: GPL-3.0-only
import json
import subprocess
import sys
import unittest
from pathlib import Path


class TestDeviceDemo(unittest.TestCase):
    def test_offline_round_trip_json(self):
        root = Path(__file__).parent.parent
        result = subprocess.run([sys.executable, "-m", "software.device_demo"],
                                cwd=root, check=False, capture_output=True,
                                text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        output = json.loads(result.stdout)
        self.assertEqual(output["backend"], "offline-software")
        self.assertFalse(output["hardware"])
        self.assertFalse(output["dpdk"])
        self.assertTrue(output["round_trip"])
        self.assertEqual(output["encode"]["status"], "OK")
        self.assertEqual(output["decode"]["status"], "OK")
        self.assertEqual(output["decode"]["input_length"], 400)


if __name__ == "__main__":
    unittest.main()
