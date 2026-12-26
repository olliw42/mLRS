import subprocess
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent


class Standalone(unittest.TestCase):
    def test_sitl_entry_points(self):
        for name in ("sitl_circle", "sitl_sweep", "sitl_bridge", "rf_bridge"):
            with self.subTest(name=name):
                out = subprocess.check_output(
                    [sys.executable, str(HERE / (name + ".py")), "--help"],
                    text=True,
                    cwd=HERE.parent,
                )
                self.assertNotIn("--shielded", out)

    def test_flight_files(self):
        self.assertTrue((HERE / "circle_flight.py").is_file())
        self.assertIn("CIRCLE_RATE", (HERE / "sitl_test.parm").read_text())
