"""Regression checks for false completion in archived A-to-C logs."""
import unittest
from unittest.mock import Mock

from ire_final_project.ire_final_project.grasp import confirm_a_grasp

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

    def test_retry_requires_reopening_and_closing(self):
        log = self.log.replace("A grasp holds the object", "A retry holds the object")
        with self.assertRaises(ValueError):
            check_attempt(log)
        line = next(l for l in log.splitlines() if "A retry holds" in l)
        prefix = line.split("A retry holds")[0]
        retry = ["A grasp empty (jaw -0.00200 m); opening and trying once more",
                 "gripper controller executed gripper open (0.0190)",
                 "gripper controller executed gripper close (-0.0020)"]

        def attempt(events):
            return log.replace(line, "".join(prefix + msg + "\n" for msg in events) + line)

        self.assertEqual(check_attempt(attempt(retry))[:2], (133.28, 137.73))
        for i in range(len(retry)):
            with self.subTest(missing=i), self.assertRaises(ValueError):
                check_attempt(attempt(retry[:i] + retry[i+1:]))


class GraspDecision(unittest.TestCase):
    def setUp(self):
        self.retry = Mock(return_value="adjusted pose")
        self.logger = Mock()

    def verify(self, *readings):
        return confirm_a_grasp("initial pose", -0.0002, Mock(side_effect=readings),
                               self.retry, self.logger)

    def test_first_pick_including_threshold(self):
        for jaw in (-0.0002, 0.00071, 0.00076, 0.00078):
            self.assertEqual(self.verify(jaw), "initial pose")
        self.retry.assert_not_called()

    def test_lift_uses_adjusted_pose(self):
        self.assertEqual(self.verify(-0.00021, 0.00071), "adjusted pose")
        self.retry.assert_called_once_with("initial pose")

    def test_stop_after_one_retry(self):
        with self.assertRaisesRegex(RuntimeError, "still empty"):
            self.verify(-0.002, -0.00021)
        self.retry.assert_called_once()
        self.logger.info.assert_not_called()

    def test_invalid_or_missing_reading(self):
        for reading in (float("nan"), float("inf"), RuntimeError("timeout")):
            for prefix in ([], [-0.002]):
                with self.subTest(reading=reading, prefix=prefix), self.assertRaises(RuntimeError):
                    self.verify(*prefix, reading)
        self.logger.info.assert_not_called()


if __name__ == "__main__":
    unittest.main()
