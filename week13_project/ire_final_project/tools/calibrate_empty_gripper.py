#!/usr/bin/env python3
"""Empty-hand gripper readback for the real B pick (moves only the gripper).

The mission accepts a grasp only if the jaw stops clearly above the reading it
gives when the same closing command meets nothing. This tool measures that
reading: it opens and closes the empty gripper several times with the
profile's command and prints (or writes) gripper_empty_closed.<target>.

Run it with the robot stationary, the arm folded and nothing between the
fingers, in the same ROS domain as the bringup. It refuses to start if the
arm or wheels are moving, if a /cmd_vel publisher exists or if the joint
states are stale.

  python tools/calibrate_empty_gripper.py --profile PROFILE.yaml --target bottle
  python tools/calibrate_empty_gripper.py --profile PROFILE.yaml --target bottle --write
"""
import argparse
import fcntl
import math
import os
import stat
import sys
import tempfile
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
WHEELS = ['wheel_left_joint', 'wheel_right_joint']
JAW = 'gripper_left_joint'
READBACK_TOL = .00035  # metres on one jaw; independent of the hardware action's 0.01 m tolerance
ARM_LIMITS_PI = [(-.9, .9), (-.57, .5), (-.3, .44), (-.57, .65)]
# The kit's ros2_control loop runs at about 4 Hz (2026-12-06: /joint_states 3.7-4.4 Hz on the Pi;
# 12-05 logs 170-280 ms per cycle), so one dropped message already exceeds 0.4 s.
MAX_JOINT_AGE_NS = .8e9


def read_joints(msg, now_ns):
    if msg is None:
        raise RuntimeError('no /joint_states')
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    if stamp <= 0 or not -.2e9 <= now_ns - stamp <= MAX_JOINT_AGE_NS:
        raise RuntimeError('invalid or stale /joint_states stamp')
    pos = dict(zip(msg.name, msg.position))
    vel = dict(zip(msg.name, msg.velocity))
    if not all(math.isfinite(pos.get(k, math.nan)) for k in ARM + WHEELS + [JAW]):
        raise RuntimeError('missing or non-finite position feedback')
    if any(not low * math.pi <= pos[name] <= high * math.pi for name, (low, high) in zip(ARM, ARM_LIMITS_PI)):
        raise RuntimeError('arm feedback outside the kit URDF joint limits')
    if not -.010 - READBACK_TOL <= pos[JAW] <= .019 + READBACK_TOL:
        raise RuntimeError('jaw outside physical travel')
    if not all(math.isfinite(vel.get(k, math.nan)) and abs(vel[k]) <= .05 for k in ARM + WHEELS):
        raise RuntimeError('arm/wheels moving or missing velocity feedback')
    return stamp, pos


def check_action(response):
    if (response is None or response.status != GoalStatus.STATUS_SUCCEEDED or response.result.stalled
            or not response.result.reached_goal or not math.isfinite(response.result.position)):
        raise RuntimeError('gripper action failed, stalled or did not reach its goal')


def settled_readings(read, position, seconds=4.):
    """Require distinct fresh measurements spanning 0.30 s at the requested position."""
    end = time.monotonic() + seconds
    samples = []
    last_stamp = None
    tolerances = {**dict.fromkeys(ARM + WHEELS, .015), JAW: .00015}
    while time.monotonic() < end:
        stamp, q = read()
        if last_stamp is not None and stamp < last_stamp:
            raise RuntimeError('joint timestamp moved backwards')
        if stamp == last_stamp:
            continue
        last_stamp = stamp
        if position is not None and abs(q[JAW] - position) > READBACK_TOL:
            samples.clear()
            continue
        samples.append((stamp, q))
        if any(max(p[k] for _, p in samples) - min(p[k] for _, p in samples) > tol
               for k, tol in tolerances.items()):
            samples = [(stamp, q)]
        if len(samples) >= 4 and stamp - samples[0][0] >= .30e9:
            return [p[JAW] for _, p in samples]
    raise RuntimeError(f'could not confirm settled real joint readings at {position} m')


def measure(move, settled, repeats, opened, command):
    settled(None)
    closed = []
    for i in range(repeats):
        move(opened)
        open_samples = settled(opened)
        move(command)
        closed_samples = settled(command)
        closed.extend(closed_samples)
        print(f'{i + 1}: open {min(open_samples):.6f}–{max(open_samples):.6f} m, '
              f'closed {min(closed_samples):.6f}–{max(closed_samples):.6f} m', flush=True)
    move(opened)
    settled(opened)
    low, high = min(closed), max(closed)
    if high + max(.00015, high - low) >= opened:
        raise RuntimeError('empty-hand readings overlap the open command')
    return low, high


def update_profile(path, original, target, command, low, high):
    """Replace just the three scalar spans, preserving comments, other targets and file mode."""
    source = original.decode()
    node = yaml.compose(source)
    for key in ('gripper_empty_closed', target):
        if not isinstance(node, yaml.MappingNode):
            raise ValueError(f'missing calibration mapping {key}')
        fields = {k.value: v for k, v in node.value}
        node = fields.get(key)
    if not isinstance(node, yaml.MappingNode):
        raise ValueError(f'missing gripper_empty_closed.{target}')
    values = dict(command=command, min=low, max=high)
    spans = [(v.start_mark.index, v.end_mark.index, repr(float(values[k.value]))) for k, v in node.value
             if k.value in values and isinstance(v, yaml.ScalarNode)]
    if len(spans) != 3 or not set(values).issubset(k.value for k, _ in node.value):
        raise ValueError('expected command, min and max in the existing calibration mapping')
    for start, end, value in sorted(spans, reverse=True):
        source = source[:start] + value + source[end:]
    expected = yaml.safe_load(original)
    targets = expected['gripper_empty_closed'].copy()
    targets[target] = {**targets[target], **values}
    expected['gripper_empty_closed'] = targets
    if yaml.safe_load(source) != expected:
        raise ValueError('could not verify the edited calibration')
    temp = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as out:
            temp = Path(out.name)
            os.fchmod(out.fileno(), stat.S_IMODE(path.stat().st_mode))
            out.write(source.encode())
            out.flush()
            os.fsync(out.fileno())
        if path.read_bytes() != original:
            raise RuntimeError('profile changed during calibration; original edits preserved')
        os.replace(temp, path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--profile', required=True)
    parser.add_argument('--target', default='bottle')
    parser.add_argument('--repeats', type=int, default=4)
    parser.add_argument('--write', action='store_true', help='store min/max in the profile')
    parser.add_argument('--yes', action='store_true', help='skip the empty-hand confirmation prompt')
    args = parser.parse_args()
    path = Path(args.profile).resolve(strict=True)
    with path.open('rb') as profile:
        try:
            fcntl.flock(profile, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            sys.exit('another empty-hand calibration is using this profile')
        original = profile.read()
        cfg = yaml.safe_load(original)
        calibrate(args, path, original, cfg)


def calibrate(args, path, original, cfg):
    command = (cfg.get('gripper_close_joint') or {}).get(args.target)
    opened = (cfg.get('gripper_open_joint') or {}).get(args.target, .014)
    if (not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (command, opened))
            or not -.010 <= command < opened <= .019 or opened - command <= 2 * READBACK_TOL):
        sys.exit(f'set gripper_close_joint.{args.target} (and gripper_open_joint) first')
    if not 2 <= args.repeats <= 10:
        sys.exit('--repeats must be 2-10')
    if not args.yes and input('그리퍼 사이가 비어 있고 팔과 차체가 멈춰 있나요? [y/N] ').strip().lower() != 'y':
        sys.exit('stopped')

    rclpy.init()
    node = rclpy.create_node('empty_gripper_calibration')
    latest = None

    def on_joint(msg):
        nonlocal latest
        latest = msg

    node.create_subscription(JointState, '/joint_states', on_joint, qos_profile_sensor_data)

    def current():
        if node.count_publishers('/cmd_vel'):
            raise RuntimeError('a /cmd_vel publisher exists; stop other robot programs first')
        return read_joints(latest, node.get_clock().now().nanoseconds)

    def read():
        rclpy.spin_once(node, timeout_sec=.05)
        return current()

    client = ActionClient(node, GripperCommand, '/gripper_controller/gripper_cmd')
    handle = None
    try:
        deadline = time.monotonic() + 3.
        while latest is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        current()
        if not client.wait_for_server(timeout_sec=4.):
            raise RuntimeError('gripper action server missing')

        def move(position):
            nonlocal handle
            current()
            goal = GripperCommand.Goal()
            goal.command.position = float(position)
            goal.command.max_effort = 0.  # the value MoveIt's gripper handle sends by default
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
            if not future.done():
                raise RuntimeError('gripper goal acceptance timeout')
            handle = future.result()
            if handle is None or not handle.accepted:
                raise RuntimeError('gripper goal rejected')
            result = handle.get_result_async()
            end = time.monotonic() + 8.
            while not result.done() and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.03)
                current()
            if not result.done():
                raise RuntimeError('gripper goal timeout')
            handle = None
            check_action(result.result())

        low, high = measure(move, lambda goal: settled_readings(read, goal), args.repeats, opened, command)
        if args.write:
            update_profile(path, original, args.target, command, low, high)
            print(f'wrote {path}', flush=True)
        print(f'gripper_empty_closed.{args.target}: command {command}, min {low:.7f}, max {high:.7f}', flush=True)
    finally:
        if handle is not None and handle.accepted:
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=2.)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
