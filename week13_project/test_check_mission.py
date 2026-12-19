"""Regression checks for false completion in archived A-to-C logs."""
import unittest

from check_mission import RESULTS, check_attempt, checked_runs


class MissionEvidence(unittest.TestCase):
    log = (RESULTS / "logs/run_20261212_2126.log").read_text(encoding="utf-8")

    def test_archive(self):
        self.assertEqual(len(list(checked_runs())), 6)

    def test_reject_false_completions(self):
        for old, new in (
            ("A grasp holds the object", "A grasp still empty after the retry"),
            ("0.00071 m", "-0.00200 m"),
            ("MoveIt executed lift", "lift skipped"),
            ("phase=NAV_C", "A pick skipped\n" + next(
                line for line in self.log.splitlines() if "phase=NAV_C" in line)),
            ("executed gripper open", "gripper failed"),
            ("ROS=133.28s", "ROS=171.00s"),
            ("phase=RELEASED", "release skipped"),
        ):
            with self.subTest(change=new):
                self.assertIn(old, self.log)
                with self.assertRaises(ValueError):
                    check_attempt(self.log.replace(old, new))

    def test_grasp_threshold(self):
        for value in ("-0.00020", "-0.00019"):
            log = self.log.replace("0.00071 m", value + " m")
            self.assertEqual(check_attempt(log)[2], float(value))
        with self.assertRaises(ValueError):
            check_attempt(self.log.replace("0.00071 m", "-0.00021 m"))

    def test_inconsistent_clocks(self):
        log = self.log.replace("wall=133.28s", "wall=133.29s")
        self.assertEqual(check_attempt(log)[0], 133.28)
        for stamp in ("133.28", "137.73"):
            with self.subTest(stamp=stamp):
                log = self.log.replace(f"wall={stamp}s", "wall=180.00s")
                with self.assertRaisesRegex(ValueError, "durations disagree"):
                    check_attempt(log)

    def test_retry_can_recover(self):
        log = self.log.replace("A grasp holds the object", "A retry holds the object")
        self.assertEqual(check_attempt(log)[:2], (133.28, 137.73))


if __name__ == "__main__":
    unittest.main()
