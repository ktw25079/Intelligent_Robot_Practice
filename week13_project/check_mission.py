"""Check one archived A-to-C attempt per log, without ROS or robot hardware."""
import json
import math
from pathlib import Path
import re

RESULTS = Path(__file__).resolve().parent / "results"
PHASES = ("PREPARE", "NAV_A", "OBSERVE_A", "DOCK_A", "PICK", "NAV_C",
          "OBSERVE_C", "DOCK_C", "PLACE", "RELEASED", "DONE")
LIMIT_S = 170.0


def check_attempt(log):
    """Require positive evidence of grasp and release, even when DONE is present."""
    events = [(float(t), msg.strip()) for t, msg in
              re.findall(r"\[([\d.]+)\] \[final_mission\]: (.+)", log)]
    if any(b[0] < a[0] for a, b in zip(events, events[1:])):
        raise ValueError("Out-of-order ROS timestamps")
    phases = [msg[6:] for _, msg in events if msg.startswith("phase=")]
    if tuple(phases) != PHASES:
        raise ValueError(f"Expected one complete A-to-C run, got {phases}")
    if re.search(r"skipping the A pick|A pick skipped|A grasp still empty", log):
        raise ValueError("Skipped or unsuccessful pick")

    def find(pattern):
        matches = [(i, m) for i, (_, msg) in enumerate(events)
                   if (m := re.fullmatch(pattern, msg))]
        if len(matches) != 1:
            raise ValueError(f"Expected exactly one event matching {pattern}")
        return matches[0]

    pick, _ = find("phase=PICK")
    grip, held = find(r"A (?P<attempt>grasp|retry) holds the object \(jaw (-?\d+\.\d+) m\)")
    lift, _ = find("MoveIt executed lift")
    carry, _ = find("MoveIt executed carry above base")
    nav, _ = find("phase=NAV_C")
    place, _ = find("phase=PLACE")
    target, _ = find("MoveIt executed perceived place")
    released, _ = find("phase=RELEASED")
    end, clock = find(r"Place \+ 2 s: ROS=([\d.]+)s wall=([\d.]+)s .*")
    home, finish = find(r"complete incl\. withdrawal: ROS=([\d.]+)s wall=([\d.]+)s")
    done, _ = find("phase=DONE")
    if not (pick < grip < lift < carry < nav < place < target < released < end < home < done):
        raise ValueError("Missing or out-of-order handling evidence")
    moves = []
    for _, msg in events[pick:grip]:
        if match := re.search(r"executed gripper (open|close)\b", msg):
            moves.append(match[1])
        elif msg.startswith("A grasp empty"):
            moves.append("empty")
    # The first open command prepares the fingers for picking.
    if moves[:1] == ["open"]:
        moves.pop(0)
    expected = ["close", "empty", "open", "close"] if held["attempt"] == "retry" else ["close"]
    if moves != expected:
        raise ValueError(f"Unexpected A grasp sequence: {moves}")
    if not any("executed gripper open" in m for _, m in events[target:released]):
        raise ValueError("No gripper open at C")
    jaw = float(held[2])
    if not math.isfinite(jaw) or jaw < -0.0002:
        raise ValueError("Gripper below the final A empty-hand threshold")
    total, withdrawal = float(clock[1]), float(finish[1])
    # Both clocks are logged to 0.01 s on the physical robot.
    for timing in (clock, finish):
        ros, wall = float(timing[1]), float(timing[2])
        if not math.isfinite(ros + wall) or abs(round(ros*100) - round(wall*100)) > 1:
            raise ValueError("ROS and wall-clock durations disagree")
    wait = events[end][0] - events[released][0]
    if not (2 <= wait <= 2.1 and 0 < total <= LIMIT_S and withdrawal >= total):
        raise ValueError("Check release wait and mission deadline")
    if abs((withdrawal - total) - (events[home][0] - events[end][0])) > .05:
        raise ValueError("Elapsed times disagree with ROS timestamps")
    times = {msg[6:]: t for t, msg in events if msg.startswith("phase=")}
    if not times["PREPARE"] <= events[end][0] - total <= times["NAV_A"] + .02:
        raise ValueError("Unexpected start of the mission timer")
    return total, withdrawal, jaw, times, events[end][0]


def checked_runs():
    runs = json.loads((RESULTS / "mission_timing.json").read_text(encoding="utf-8"))["runs"]
    paths = {r["log"] for r in runs}
    if len(runs) != 6 or len(paths) != 6 or paths != {
            f.relative_to(RESULTS).as_posix() for f in (RESULTS / "logs").glob("run_*.log")}:
        raise ValueError("Expected the six distinct archived runs")
    for run in runs:
        log = (RESULTS / run["log"]).read_text(encoding="utf-8")
        total, withdrawal, jaw, phases, end = check_attempt(log)
        if (total != run["place_plus_2s_from_navigation_start_s"]
                or withdrawal != run["complete_including_withdrawal_s"]
                or run["result"] != "success"):
            raise ValueError(f"Check recorded totals and result in {run['log']}")
        yield run, total, jaw, phases, end


if __name__ == "__main__":
    for record, seconds, joint, _, _ in checked_runs():
        print(f"{record['run']}  jaw {joint*1000:.2f} mm  release + 2 s {seconds:.2f} s"
              f"  margin {LIMIT_S-seconds:.2f} s")
    print("PASS: recorded A-to-C sequence and timing. Object stability requires video.")
