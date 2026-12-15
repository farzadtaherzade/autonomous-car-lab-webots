"""Run with python tools/test_dashboard.py from the project root."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from dashboard import LENGTH, Run, Session, score


class DashboardTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        mock = patch("dashboard.subprocess.Popen")
        self.addCleanup(mock.stop)
        mock.start()
        self.run = Run(self.folder, "python", True)

    def test_three_laps(self):
        for i in range(1, 901):
            result = self.run.frame(
                {
                    "t": i * 0.2,
                    "progress_m": i * LENGTH / 300,
                    "lat_err_true_m": 0.02,
                    "cap": 0.5,
                    "laps": i // 300,
                    "cpu_s": i * 0.01,
                }
            )
        self.assertEqual(result, "Finished")
        self.assertEqual(self.run.data["laps"], [60, 60, 60])
        self.assertAlmostEqual(self.run.data["rms"], 20)
        self.assertAlmostEqual(self.run.data["cpu_per_m"], 9 / (3 * LENGTH))

    def test_shortcut(self):
        self.assertEqual(
            self.run.frame({"t": 0.1, "progress_m": 5, "lat_err_true_m": 0}),
            "Off course",
        )

    def test_score(self):
        runs = {
            k: {"status": "Finished", "laps": [t] * 3, "cpu_per_m": c, "rms": 10}
            for k, t, c in (("python", 50, 2), ("cpp", 100, 1))
        }
        score(runs)
        self.assertEqual(runs["python"]["score"], 82.5)
        self.assertEqual(runs["cpp"]["score"], 80)

    def test_live_comparison(self):
        self.run.scored = False
        for i in range(402):
            old = i < 200
            self.run.frame(
                {
                    "t": i * 0.016,
                    "cap": 0.5,
                    "lookahead_limit": 0.42 if old else 0.32,
                    "lat_err_true_m": -0.01 if old else 0.02,
                    "progress_m": i * 0.008,
                    "v_true": 0.49,
                    "cpu_percent": 60 if old else 50,
                    "laps": 0,
                }
            )
        change = self.run.data["change"]
        self.assertAlmostEqual(change["before"][1], 10)
        self.assertAlmostEqual(change["after"][1], 20)
        self.assertEqual(change["after"][2], 50)

    def test_practice_bounds(self):
        session = Session()
        session.state["mode"] = "race"
        session.active["python"] = self.run
        session.tune("both", 0.55, 0.35)
        self.assertEqual(self.run.speed.read_text(), "0.55")
        self.assertEqual((self.run.folder / "lookahead").read_text(), "0.35")
        with self.assertRaises(ValueError):
            session.tune("both", 0.65, 0.99)
        self.assertEqual(self.run.speed.read_text(), "0.55")

    def test_lock(self):
        session = Session()
        session.state["mode"] = "benchmark"
        with self.assertRaises(ValueError):
            session.tune("both", 0.75)

    def test_sequential(self):
        with (
            patch("dashboard.STORE", self.folder),
            patch.object(Run, "finish"),
            patch.object(Run, "update", return_value="Off course"),
        ):
            session = Session()
            session.start("benchmark")
            self.assertEqual(list(session.active), ["python"])
            session.update()
            self.assertEqual(list(session.active), ["cpp"])
            session.update()
            self.assertFalse(session.active)
            self.assertTrue((session.folder / "result.json").exists())


if __name__ == "__main__":
    unittest.main()
