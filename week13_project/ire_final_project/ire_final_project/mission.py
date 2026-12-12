"""One attempt: Start -> A (marker) or B (AI) -> C (marker) -> stop."""
import argparse
import json
import math
import time
from collections import deque
from copy import copy
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetStateValidity
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .bench_marker import BenchMarker
from .geometry import in_silhouette_range, item_row_face, objects_bearing, scan_round_near, silhouette_range
from .lift_evidence import (body_patch_pixels, check_hand, check_object_rise, check_patch_bounds,
                            check_patches_after_closing, check_rise, check_visible_patches,
                            decode_lift_image, grip_calibration, lift_evidence_mode, lower_body_radius)
from .geometry import (distance_field, edge_ghosts, face_line, horizontal_grasp_joints, marker_normal, match_scan, matrix,
                       object_at_pixel, pixel_ray, point, ray_on_face, scan_points, scan_target_on_ray, shelf_normal)

BASE = 'base_footprint'
CAMERA_X = .076  # nominal lens position ahead of the axle; only for B marker view geometry
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_gains(cfg):
    """Heading gain (1/s) and turn-rate cap (rad/s) for in-place turns and docking.

    The real kit's ros2_control loop runs at about 4 Hz, so a command shows in the
    odometry 0.5-1 s later. With the Gazebo values (1.8 1/s, 0.55 rad/s) the real base
    swung +-30-50 deg while docking and overshot a 0.094 rad turn to 0.216 rad (12-06
    bench B 3rd/4th); a gain below about 0.8 1/s keeps that delay loop damped.
    """
    return (1.8, .55) if cfg.get('simulation', True) else (.8, .25)


def merge(base, extra):
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def back_by(candidates, extra):
    """Waypoint candidates (back, up) moved `extra` metres further back from the goal."""
    if not candidates or not extra:
        return candidates
    return [(float(back) + extra, float(up)) for back, up in candidates]


def a_foot_offsets(along, aside, spread, width, to_grasp, noise_limit=.015):
    """Grasp offsets from stopped per-beam LiDAR returns around the real A tag target.

    along/aside: return positions relative to the tag target (m, along the approach and to
    its left); spread: per-beam max-min range over the stopped sweeps. Returns
    (sideways, deeper, (returns, width_seen, noise)) or (None, None, reason).

    12-07 00:12 (success): per-beam spread <= 0.7 cm, foot face 0.1 cm from the tag face,
    8 cm wide. 00:56 (miss): with the Pi under-voltage the same stopped beams jumped
    0.12-0.27 m (median spread ~10 cm); a half-foot group gave +2.1 cm aside.
    """
    win = (np.abs(aside) < .10) & (along > -.06) & (along < .08)
    if win.sum() < 6:
        return None, None, f'only {int(win.sum())} returns near the tag target'
    a, d, s = aside[win], along[win], spread[win]
    steady = s[np.isfinite(s)]
    if len(steady) < 4:
        return None, None, 'too few beams with three stopped returns'
    noise = float(np.median(steady))
    if noise > noise_limit:
        return None, None, f'LiDAR unsteady at rest (median per-beam spread {noise * 100:.1f} cm)'
    centre = np.abs(a) < .05
    if centre.sum() < 4:
        return None, None, 'no returns within 5 cm of the tag line'
    # The foot is the nearest face; the divider wall stands 5-12 cm behind it.
    near = float(np.percentile(d[centre], 20))
    keep = d < near + .025
    order = np.argsort(a[keep])
    fa, fd = a[keep][order], d[keep][order]
    breaks = np.where(np.diff(fa) > .015)[0] + 1
    groups = [g for g in np.split(np.arange(len(fa)), breaks) if len(g) >= 4]
    groups = [g for g in groups if .5 * width <= fa[g[-1]] - fa[g[0]] <= width + .03]
    if not groups:
        return None, None, 'no foot-wide group of returns in front'
    g = min(groups, key=lambda g: abs((fa[g[0]] + fa[g[-1]]) / 2))
    inner = g[len(g) // 4: len(g) - len(g) // 4] if len(g) >= 8 else g
    face = float(np.median(fd[inner]))
    # Face line along = c + slope * aside: the foot face's tilt against the approach direction.
    slope = float(np.polyfit(fa[g], fd[g], 1)[0]) if len(g) >= 5 else 0.
    return (fa[g[0]] + fa[g[-1]]) / 2, face + to_grasp, (len(g), fa[g[-1]] - fa[g[0]], noise, slope)


def load_profile(name):
    path = Path(name)
    if not path.is_file():
        path = Path(get_package_share_directory('ire_final_project')) / 'config' / (name + '.yaml')
    with path.open() as stream:
        cfg = yaml.safe_load(stream)
    # A variant names the profile it changes; nested keys merge, other values replace.
    parent = cfg.pop('extends', None)
    return merge(load_profile(str(path.with_name(parent + '.yaml'))), cfg) if parent else cfg


def station_marker_size(cfg, room):
    """Black side visible at this station, in metres, or the tracker default.

    A list names printed sides that share one ID (C: 25 and 50 mm faces). The
    side facing the robot is then chosen on arrival and a tuple is returned.
    """
    size = cfg['stations'][room].get('marker_size')
    if size is None or (isinstance(size, str) and not size.strip()):
        return cfg.get('marker_size')
    sizes = size if isinstance(size, list) else [size]
    if (not sizes or any(type(s) not in (float, int) or not math.isfinite(s) or s <= 0 for s in sizes)
            or (len(sizes) > 1 and min(b / a for a, b in zip(sorted(sizes), sorted(sizes)[1:])) < 1.3)):
        raise ValueError(f'stations.{room}.marker_size must be a positive length in metres '
                         'or a list of printed sides at least 1.3 times apart')
    return sizes[0] if len(sizes) == 1 else tuple(sorted(sizes))


def attempt_settings(cfg, room, target, mode, at_b=False, bench_marker=None):
    """Validate the same static measurements offline and before any motion."""
    problems = []
    stations = (room,) if at_b else (room, 'C')

    def numeric(value):
        return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)

    def vector3(value):
        return isinstance(value, (list, tuple)) and len(value) == 3 and all(map(numeric, value))

    if not numeric(cfg.get('front_x')) or not numeric(cfg.get('rear_x')):
        problems.append('front_x / rear_x')
    if not at_b or bench_marker is not None:
        if not cfg.get('family') or not numeric(cfg.get('marker_size')) or cfg['marker_size'] <= 0.:
            problems.append('family / marker_size (visible black side in metres)')
    close = cfg.get('gripper_close_joint') or {}
    closed = close.get(target, close.get('default'))
    opens = cfg.get('gripper_open_joint') or {}
    opened = opens.get(target, opens.get('default', .014))  # A has no target name
    tolerance = (cfg.get('gripper_open_tolerance') or {}).get(target, .001)
    if not numeric(closed) or not numeric(opened) or closed >= opened:
        problems.append(f'gripper_close_joint.{target or "default"} / gripper_open_joint')
    if not numeric(tolerance) or tolerance <= 0.:
        problems.append('gripper_open_tolerance')
    empty_limit = None
    for name in stations:
        if not at_b and not vector3((cfg.get('rooms') or {}).get(name)):
            problems.append(f'rooms.{name} [x, y, yaw]')
        station = cfg['stations'][name]
        if name != 'B':
            if not cfg['simulation']:
                try:
                    station_marker_size(cfg, name)
                except ValueError as exc:
                    problems.append(str(exc))
            if type(station.get('id')) is not int or station['id'] < 0:
                problems.append(f'stations.{name}.id')
            if not vector3(station.get('offset')):
                problems.append(f'stations.{name}.offset [depth, left, height]')
            continue
        height = (station.get('grasp_height_above_surface') or {}).get(target) if not cfg['simulation'] else None
        offset = (station.get('grasp_z_offsets') or {}).get(target, station.get('grasp_z_offset'))
        if ((height is not None and (not numeric(height) or height <= 0.))
                or (height is None and not numeric(offset))):
            problems.append(f'B.grasp_height_above_surface.{target} or B.grasp_z_offset')
        depth = station.get('shelf_to_object')
        tag_depth = (station.get('marker_to_object') or {}).get(target)
        # The bench names its fixture ID per attempt; a course run uses B.align_marker.
        marker_id = bench_marker if at_b else station.get('align_marker')
        if not at_b and marker_id is not None:
            if type(marker_id) is not int or marker_id < 0:
                problems.append('stations.B.align_marker (marker ID on the B box face)')
            if cfg['simulation'] or mode not in ('sam', 'hybrid'):
                problems.append('B.align_marker is used only by a real SAM/hybrid B run')
            try:
                if not numeric(station_marker_size(cfg, 'B')):
                    problems.append('stations.B.marker_size must be one printed side')
            except ValueError as exc:
                problems.append(str(exc))
        tagged = (marker_id is not None and not cfg['simulation'] and mode in ('sam', 'hybrid')
                  and numeric(tag_depth))
        # Without a marker or a wall offset, a real SAM pick ranges the object from its mask width.
        camera = (station.get('camera_depth') is True and depth is None and not tagged
                  and not cfg['simulation'] and mode in ('sam', 'hybrid'))
        if (depth is None and not tagged and not camera) or (depth is not None and not numeric(depth)):
            problems.append('B.shelf_to_object' + (f' or B.marker_to_object.{target}' if marker_id is not None else '')
                            + (' (camera_depth needs a real SAM/hybrid run)' if station.get('camera_depth') else ''))
        if (at_b or marker_id is not None or camera) and (depth is None or numeric(depth) and depth < 0):
            edge = station.get('support_front')
            if not numeric(edge) or edge < 0.:
                problems.append('B.support_front')
        if not cfg['simulation']:
            if mode in ('sam', 'hybrid'):
                bounds = (station.get('sam_diameter_range') or {}).get(target)
                if (not isinstance(bounds, (list, tuple)) or len(bounds) != 2
                        or not all(map(numeric, bounds)) or not 0 < bounds[0] <= bounds[1]):
                    problems.append(f'stations.B.sam_diameter_range.{target}')
            try:
                empty_limit = grip_calibration(cfg, target, closed, opened)
            except ValueError as exc:
                problems.append(str(exc))
            if not numeric((station.get('center_to_front') or {}).get(target)):
                problems.append(f'B.center_to_front.{target}')
            if (target == 'cup' and cfg.get('b_lift_evidence') != 'gripper'
                    and not numeric((station.get('lift_patch_radius') or {}).get(target))):
                problems.append('B.lift_patch_radius.cup')
    if problems:
        raise ValueError('미입력 또는 잘못된 설정값\n  - ' + '\n  - '.join(problems))
    return closed, opened, tolerance, empty_limit


class Mission(Node):
    def __init__(self, cfg, at_b=False):
        super().__init__('final_bench_mission' if at_b else 'final_mission')
        self.cfg = cfg
        self.at_b = at_b
        self.b_hold_check = None
        self.b_hold_subscription = None
        self.pending_goal = None
        self.stopping_goal = False
        self.b_view_marker = None
        # A person may take up to 70 s to click the frozen SAM frame.
        self.tf = Buffer(cache_time=Duration(seconds=80))
        self.listener = TransformListener(self.tf, self)
        if not at_b:
            self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.nav_through = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
            self.nav_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.move = ActionClient(self, MoveGroup, '/move_action')
        self.gripper_action = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.arm_validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.arm_exec = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        prefix = '/final/bench' if at_b else '/final'
        self.events = self.create_publisher(String, prefix + '/state', LATCHED)
        self.replies = self.create_publisher(String, prefix + '/command_result', LATCHED)
        self.requests = self.create_publisher(String, '/final/vision_request', LATCHED)
        self.create_subscription(String, prefix + '/command', self.command, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, cfg['camera_info'], self.on_info, qos_profile_sensor_data)
        self.create_subscription(PointStamped, '/final/pixel', self.on_pixel, 10)
        if not at_b:
            self.create_subscription(OccupancyGrid, '/map', self.on_map, MAP_QOS)
        self.imu = self.b_yaw_ref = None
        if not cfg['simulation']:
            self.create_subscription(Imu, cfg.get('imu_topic', '/imu_broadcaster/imu'), self.on_imu,
                                     qos_profile_sensor_data)
        self.scan = self.info = self.pixel = self.next_run = self.active_goal = self.map = self.b_ray = None
        self.map_field = None
        self.vision_scans = []
        self.waiting_command = None
        self.request_stamp = 0
        self.command_steps = ()
        # 12-07 16:00 user: in A the operator may type "C 지점으로 가" any time after the start; keep it until the gate.
        self.early_commands = set()
        self.phase('IDLE')

    def on_scan(self, msg):
        self.scan = msg
        if self.state == 'OBSERVE_B':
            self.vision_scans.append(msg)

    def on_info(self, msg):
        self.info = msg

    def on_map(self, msg):
        self.map = msg

    def on_imu(self, msg):
        self.imu = msg

    def yaw_drift(self):
        """Odometry minus IMU yaw (rad) at rest, or None without a fresh IMU."""
        imu = getattr(self, 'imu', None)
        if self.cfg['simulation'] or imu is None or not self.fresh(imu.header.stamp, .5):
            return None
        base = self.lookup('odom', BASE, fresh=.5)
        if base is None:
            return None
        q = imu.orientation
        return wrap(math.atan2(base[1, 0], base[0, 0])
                    - math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def mark_yaw(self):
        """Remember the odometry/IMU yaw offset when the B target is fixed in odom."""
        self.b_yaw_ref = self.yaw_drift()
        if self.b_yaw_ref is None and not self.cfg['simulation']:
            self.get_logger().warn('no fresh IMU yaw at rest; the B target keeps the odometry heading')

    def correct_yaw(self, center, normal, label):
        """Rotate the odom B target about the base by the odometry yaw error since mark_yaw.

        12-06 13:41 bench: wheel odometry turned 0.5 deg less than the IMU between the
        close SAM 2 image and the grasp (and 1.5 deg over the 0.4 m approach). In-place
        turns put that error about the base, about 3 mm sideways at the target.
        Call only at rest: odometry arrives at about 4 Hz.
        """
        ref = getattr(self, 'b_yaw_ref', None)
        drift = self.yaw_drift() if ref is not None else None
        if drift is None:
            return
        base = self.lookup('odom', BASE, fresh=.5)
        error = wrap(drift - ref)
        self.b_yaw_ref = drift
        rot = np.array([[math.cos(error), -math.sin(error)], [math.sin(error), math.cos(error)]])
        before = center[:2].copy()
        center[:2] = rot @ (center[:2] - base[:2, 3]) + base[:2, 3]
        normal[:2] = rot @ normal[:2]
        if abs(error) > math.radians(.1):
            self.get_logger().info(f'B {label}: odometry yaw drifted {math.degrees(error):+.2f} deg from the IMU '
                                   f'since the target was fixed; target moved '
                                   f'{np.linalg.norm(center[:2] - before) * 1000:.1f} mm about the base')

    def on_pixel(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.state not in ('OBSERVE_B', 'DOCK_B') or stamp < self.request_stamp:
            return
        ahead = (stamp - self.get_clock().now().nanoseconds) / 1e9
        if ahead > .2:
            # 12-06 13:12: camera_ros stamped frames 0.63 s ahead of the system clocks after a reboot.
            self.get_logger().error(f'vision pixel stamped {ahead:.2f} s in the future: camera clock skew; '
                                    'restart the camera node')
            return
        self.pixel = msg

    def command(self, msg):
        key, accepted, reason = None, False, None
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('expected command object')
            key = data.get('command_id')
            action = data.get('action')
            if action == 'start' and self.stopping_goal:
                raise ValueError('waiting for the previous motion to stop')
            if action == 'start' and self.state in ('IDLE', 'DONE', 'FAILED') and self.next_run is None:
                room = data['scenario']
                target, mode, guided = data.get('target', ''), data.get('vision', 'yolo'), data.get('guided', False)
                if room not in ('A', 'B') or mode not in ('yolo', 'sam', 'hybrid') or not isinstance(guided, bool):
                    raise ValueError('invalid scenario, vision mode or guided flag')
                if not isinstance(target, str) or (room == 'B' and not target.strip()):
                    raise ValueError('B requires a target in the start command')
                wait_for_c = data.get('wait_for_c', False)
                if not isinstance(wait_for_c, bool) or (wait_for_c and guided):
                    raise ValueError('choose one command sequence')
                if room == 'A' and guided:
                    raise ValueError('guided pick/place commands are used only in B')
                at_b = data.get('at_b', False)
                marker = data.get('bench_marker')
                if type(at_b) is not bool or at_b != self.at_b:
                    raise ValueError('start command must match the launched competition or B-table mode')
                if marker is not None and (not at_b or type(marker) is not int or marker < 0):
                    raise ValueError('bench marker requires an at-B attempt and a nonnegative marker ID')
                if at_b:
                    # 12-06 23:4x user: practise A at a spot without the map (find the marker, align, pick).
                    practice_a = room == 'A' and marker is None
                    if (not practice_a and (room != 'B' or target.strip().lower() not in ('bottle', 'cup'))) \
                            or guided or wait_for_c:
                        raise ValueError('station practice requires A, or B with a bottle or cup, '
                                         'without travel commands')
                    self.check_bench_publishers()
                self.command_time = time.monotonic()
                steps = ('pick', 'go_c', 'place') if guided else ()
                if wait_for_c:
                    steps = ('go_c',)
                self.next_run = room, target.strip().lower(), mode, steps, marker
                self.early_commands = set()
                accepted = True
            elif self.waiting_command is not None and action == self.waiting_command:
                self.get_logger().info(f'command accepted: {action}')
                self.waiting_command = None
                accepted = True
            elif action == 'go_c' and action not in self.early_commands and (
                    (self.next_run is not None and action in self.next_run[3]) or
                    (self.state not in ('IDLE', 'DONE', 'FAILED') and action in self.command_steps)):
                # Typed before the robot reached the gate: the gate will not wait for it.
                self.get_logger().info(f'command accepted early: {action}')
                self.early_commands.add(action)
                accepted = True
            else:
                self.get_logger().warn(f'ignored command {action} in {self.state}')
        except (ValueError, KeyError, TypeError) as exc:
            reason = str(exc)
            self.get_logger().warn(f'invalid command: {reason}')
        if key is not None:
            result = dict(command_id=key, accepted=accepted, state=self.state)
            if reason:
                result['reason'] = reason
            self.replies.publish(String(data=json.dumps(result)))

    def check_bench_publishers(self):
        own = self.get_name(), self.get_namespace()
        publishers = [(p.node_name, p.node_namespace) for p in self.get_publishers_info_by_topic('/cmd_vel')]
        if publishers != [own]:
            raise ValueError(f'B-table practice requires exclusive /cmd_vel; currently {publishers}')
        subscriptions = self.get_subscriptions_info_by_topic('/final/bench/command')
        if [(s.node_name, s.node_namespace) for s in subscriptions] != [own]:
            raise ValueError('run exactly one B-table mission server')

    def phase(self, name):
        self.state = name
        self.events.publish(String(data=name))
        self.get_logger().info(f'phase={name}')

    def spin(self, timeout=0.05):
        rclpy.spin_once(self, timeout_sec=timeout)
        if self.stopping_goal and time.monotonic() >= self.next_stop_brake:
            self.drive()
            self.next_stop_brake = time.monotonic() + .1
        if self.b_hold_check is not None:
            self.b_hold_check()

    def fresh_tf(self, target, source, label, first=2.):
        """A fresh (<0.5 s) transform. 12-12 real: a 2 s Wi-Fi/DDS gap at OBSERVE_A ('timed out waiting
        for odometry') skipped the A pick and failed the run. On the real robot stop the base and wait
        up to data_gap_wait more seconds for the stream to come back before giving up."""
        try:
            return self.wait(lambda: self.lookup(target, source, fresh=.5), first, label)
        except RuntimeError:
            if self.cfg.get('simulation', True) or not rclpy.ok():
                raise
            self.drive()
            extra = float(self.cfg.get('data_gap_wait', 8.))
            self.get_logger().warn(f'{label}: no fresh data for {first:g} s (Wi-Fi gap?); stopped, waiting up to {extra:g} s more')
            found = self.wait(lambda: self.lookup(target, source, fresh=.5), extra, label)
            self.get_logger().info(f'{label}: data back, continuing')
            return found

    def wait(self, fn, seconds, description):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if self.b_hold_check is not None:
                self.b_hold_check()
            result = fn()
            if result is not None and result is not False:
                return result
            self.spin()
        raise RuntimeError(f'timed out waiting for {description}')

    def pause(self, seconds):
        start = self.get_clock().now().nanoseconds
        self.wait(lambda: self.get_clock().now().nanoseconds - start >= seconds * 1e9,
                  max(10., seconds * 5.), 'ROS clock')

    def action(self, client, goal, label, timeout):
        if self.b_hold_check is not None:
            self.wait(client.server_is_ready, 5., label + ' action server')
            self.b_hold_check()
        elif not client.wait_for_server(timeout_sec=5.):
            raise RuntimeError(f'{label}: action server unavailable')
        sent = client.send_goal_async(goal)
        self.pending_goal = sent
        self.wait(sent.done, 5., label + ' acceptance')
        handle = sent.result()
        self.pending_goal = None
        if not handle or not handle.accepted:
            raise RuntimeError(f'{label}: goal rejected')
        self.active_goal = handle
        future = handle.get_result_async()
        self.wait(future.done, timeout, label)
        if self.b_hold_check is not None:
            self.b_hold_check()
        self.active_goal = None
        response = future.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{label}: action status {response.status}')
        return response.result

    def navigate(self, room, via=None):
        def stamped(x, y, yaw):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            return pose

        x, y, yaw = self.cfg['rooms'][room]
        self.phase('NAV_' + room)
        # 12-09 real: Nav2 answered 'Reached the goal!' 0.3 ms after a Start->A goal (robot still at
        # Start, TF cache errors at ~1 Hz odom), so A was observed from Start and skipped. Trust a
        # success only when the map pose is near the goal; otherwise send the goal again.
        limit = float(self.cfg.get('nav_reach_check', .45))
        # 12-09 12:41 real: A picked, then Nav2 C crawled (RPP 'collision ahead', patience, spin, backup)
        # into the 120 s limit and the attempt ended with the object in the gripper. After a timeout or
        # an abort, stop, refit AMCL to the map and send the goal once more straight to the station.
        retries = int((self.cfg.get('nav_retry') or {'C': 1}).get(room, 0))
        early = 0
        # 12-09 13:00 real: AMCL was 0.225 rad off when leaving A; in the divider gap past the first
        # waypoint the local costmap sat rotated against the map and RPP turned and drove back and forth
        # for 43 s ('Failed to make progress'), then 'collision ahead' (NAV_C 71.5 s). Stop at the first
        # waypoint, refit AMCL to the map from a short stopped sweep, then drive the rest.
        fit = (self.cfg.get('relocalize_via') or {}).get(room)
        if via and fit and not self.cfg['simulation']:
            (px, py), (qx, qy) = via[0][:2], (via[1][:2] if len(via) > 1 else (x, y))
            try:
                self.get_logger().info(f'Nav2 {room}: first waypoint {tuple(map(float, via[0][:2]))}, then AMCL refit')
                self.action(self.nav, NavigateToPose.Goal(pose=stamped(px, py, math.atan2(qy - py, qx - px))),
                            'Nav2 ' + room, 120)
                self.drive()
                self.relocalize(f'Nav2 {room} waypoint', fit)
                via = via[1:]
            except (RuntimeError, ValueError) as exc:
                text = str(exc)
                if f'action status {GoalStatus.STATUS_CANCELED}' in text or not rclpy.ok():
                    raise
                self.get_logger().warn(f'Nav2 {room} first-waypoint refit skipped ({text}); driving the whole route')
                self.halt_action('Nav2 ' + room)
        while True:
            try:
                if not via:
                    self.action(self.nav, NavigateToPose.Goal(pose=stamped(x, y, yaw)), 'Nav2 ' + room, 120)
                else:
                    # 12-07 user: other teams pass a point in the open middle of the map between A and C.
                    # Head each via point toward the next point so the route does not turn at it.
                    points = [tuple(map(float, p[:2])) for p in via] + [(float(x), float(y))]
                    poses = [stamped(px, py, math.atan2(qy - py, qx - px))
                             for (px, py), (qx, qy) in zip(points[:-1], points[1:])] + [stamped(x, y, yaw)]
                    self.get_logger().info(f'Nav2 {room} through {points[:-1]}')
                    self.action(self.nav_through, NavigateThroughPoses.Goal(poses=poses), 'Nav2 ' + room, 120)
            except RuntimeError as exc:
                text = str(exc)
                failed = 'timed out waiting for Nav2' in text or f'action status {GoalStatus.STATUS_ABORTED}' in text
                if retries <= 0 or not failed or not rclpy.ok():
                    raise
                retries -= 1
                self.get_logger().warn(f'Nav2 {room} failed ({text}); stopping, refitting AMCL and sending '
                                       f'{room} once more without waypoints')
                self.halt_action('Nav2 ' + room)
                if not self.cfg['simulation']:
                    try:
                        self.relocalize(f'Nav2 {room} retry', {'reach': [.35, .25], 'scans': 5})
                    except (RuntimeError, ValueError) as err:
                        self.get_logger().warn(f'Nav2 {room} retry AMCL fit failed: {err}')
                via = None
                continue
            if self.cfg['simulation'] or limit <= 0:
                return
            try:
                pose = self.wait(lambda: self.lookup('map', BASE), 2, 'map pose after Nav2')
            except RuntimeError:
                return
            miss = math.hypot(pose[0, 3] - x, pose[1, 3] - y)
            if miss <= limit:
                return
            early += 1
            if early > 2:
                raise RuntimeError(f'Nav2 {room} kept reporting success away from the goal')
            self.get_logger().warn(f'Nav2 {room} reported success {miss:.2f} m from the goal; sending it again '
                                   f'({early}/2)')
            self.pause(.5)

    def halt_action(self, label):
        """Cancel the running action goal and wait briefly; never let a stuck cancel hold the attempt."""
        self.drive()
        if self.pending_goal is None and self.active_goal is None:
            return
        self.stop()
        if self.stopping_goal:
            try:
                self.wait(lambda: not self.stopping_goal, 6., label + ' stop')
            except RuntimeError:
                self.get_logger().warn(f'{label}: stop unconfirmed; continuing')
                self.stopping_goal = False
                self.pending_goal = self.active_goal = None
        self.drive()

    def joints(self, group, names, values, label, tolerance=.001):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 3
        req.allowed_planning_time = 3.
        real_arm = group == 'arm' and not self.cfg['simulation']
        # 12-07 user: as fast as possible. Transit moves at twice the speed; the moves that place
        # the fingers around an object or on a shelf keep 0.25.
        fast = real_arm and label in self.cfg.get('fast_arm_moves', ())
        req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = \
            float(self.cfg.get('fast_arm_scaling', .5)) if fast else 0.25
        req.start_state.is_diff = True
        # 12-07 real: MoveIt's executor rejected 3 of ~9 moves per run ('start point deviates
        # more than 0.05', joint states ~2-4 Hz; allowed_start_tolerance is fixed upstream) and
        # each retry cost ~2.5 s. Plan with MoveIt, send the plan to the arm controller directly.
        goal.planning_options.plan_only = bool(real_arm and self.cfg.get('arm_direct_execution'))
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(val), tolerance_above=tolerance,
                            tolerance_below=tolerance, weight=1.)
            for name, val in zip(names, values)
        ])]
        try:
            result = self.action(self.move, goal, label, 30)
        except RuntimeError as exc:
            # 12-06 23:32 real A: after pre-grasp MoveIt aborted the pick with 'start point deviates
            # from current robot state more than 0.05' (joint4 -0.314 planned, -0.371 read; joint
            # states ~2 Hz). The upstream move_group launch fixes allowed_start_tolerance at 0.05 and
            # a runtime 'ros2 param set' is never used. Let the joint states settle, then plan again.
            if self.cfg['simulation'] or f'action status {GoalStatus.STATUS_ABORTED}' not in str(exc):
                raise
            self.get_logger().warn(f'{label}: MoveIt aborted ({exc}); waiting 1 s for joint states, retrying once')
            self.pause(1.)
            result = self.action(self.move, goal, label, 30)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'{label}: MoveIt error {result.error_code.val}')
        if goal.planning_options.plan_only:
            plan = result.planned_trajectory.joint_trajectory
            if not plan.points:
                raise RuntimeError(f'{label}: MoveIt returned an empty plan')
            done = self.action(self.arm_exec, FollowJointTrajectory.Goal(trajectory=plan), label + ' (controller)', 30)
            if done.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
                raise RuntimeError(f'{label}: arm controller error {done.error_code} {done.error_string}')
        self.get_logger().info(f'MoveIt executed {label}')

    def arm(self, xyz, label):
        self.joints('arm', ['joint1', 'joint2', 'joint3', 'joint4'],
                    horizontal_grasp_joints(xyz), label)

    def stow(self):
        self.joints('arm', ['joint1', 'joint2', 'joint3', 'joint4'], [0., -1., .7, .3], 'carry/home')

    def move_jaw(self, position, label, tolerance=.001):
        if self.cfg['simulation']:
            self.joints('gripper', ['gripper_left_joint'], [position], label, tolerance=tolerance)
            return
        # Real robot: send the gripper controller its goal directly. MoveIt's execution
        # monitor allows about 0.8 s for a jaw move (1.2 x planned duration + 0.5 s), and the
        # kit's ~4 Hz control loop needs longer from a closed jaw (12-06 12:25 bench: open
        # cancelled at 0.82 s with the jaw unmoved at 0.0038).
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 0.  # the value MoveIt's gripper handle sends
        self.action(self.gripper_action, goal, label, 8.)
        self.get_logger().info(f'gripper controller executed {label} ({position:.4f})')

    def grip(self, opening):
        self.move_jaw(self.open_joint if opening else self.closed_joint,
                      'gripper open' if opening else 'gripper close',
                      tolerance=self.open_tolerance if opening else .001)

    def open_arm_waypoint(self, goal, approach, candidates=None):
        # On a low box the shoulder can reach a pose where the wrist intersects
        # the robot's LiDAR. Check the open-finger entry/withdrawal pose against
        # MoveIt's actual scene. MoveGroup still plans and checks the whole path.
        if self.b_hold_check is not None:
            self.wait(self.arm_validity.service_is_ready, 3., 'MoveIt arm state validity service')
        elif not self.arm_validity.wait_for_service(timeout_sec=3.):
            raise RuntimeError('MoveIt arm state validity service unavailable')
        req = GetStateValidity.Request()
        req.group_name = 'arm'
        req.robot_state.is_diff = True
        joints = req.robot_state.joint_state
        joints.name = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'gripper_right_joint']
        if candidates is None:
            candidates = ((.045, 0.), (.035, 0.), (.025, 0.), (.025, .020), (.035, .035))
        for back, up in candidates:
            candidate = goal.copy()
            candidate[:2] -= back * approach
            candidate[2] += up
            try:
                joints.position = [*horizontal_grasp_joints(candidate), self.open_joint, self.open_joint]
            except ValueError:
                continue
            reply = self.arm_validity.call_async(req)
            self.wait(reply.done, 3., 'MoveIt waypoint check')
            if reply.result().valid:
                self.get_logger().info(f'open-gripper waypoint {back*100:.1f} cm back, {up*100:.1f} cm above target')
                return candidate
        raise RuntimeError('no reachable, collision-free open-gripper waypoint near target')

    def lookup(self, target, source, fresh=None, stamp=None):
        try:
            tf = self.tf.lookup_transform(target, source, Time() if stamp is None else Time.from_msg(stamp))
            if fresh is not None and not self.fresh(tf.header.stamp, fresh):
                return None
            return matrix(tf)
        except TransformException:
            return None

    def lookup_marker(self, target, room, fresh, sizes=None):
        """Compose a real ROBOTIS tag at camera exposure time about the lens origin.

        With sizes, return one pose per printed side from the same detection.
        """
        name = 'ar_marker_' + str(self.cfg['stations'][room]['id'])
        if self.cfg['simulation']:
            found = self.lookup(target, name, fresh=fresh)
            return found if sizes is None or found is None else [found] * len(sizes)
        side = None
        if sizes is None:
            side = (getattr(self, 'marker_choice', None) or {}).get(room) or station_marker_size(self.cfg, room)
            if isinstance(side, tuple):
                raise RuntimeError(f'{room} marker side not chosen yet among {side} m')
        camera_frame = 'camera_rgb_frame'
        try:
            measured = self.tf.lookup_transform(camera_frame, name, Time())
        except TransformException:
            return None
        stamp = measured.header.stamp
        if not self.fresh(stamp, fresh):
            return None
        camera = self.lookup(target, camera_frame, stamp=stamp)
        if camera is None:
            return None
        # The tracker already converts optical axes to RGB (x forward, y left, z up).
        # These are residual angles relative to the published camera TF. An already
        # calibrated camera TF uses zero residuals for the same two axes.
        yaw, pitch = self.cfg.get('camera_yaw') or 0., self.cfg.get('camera_pitch') or 0.
        if not (math.isfinite(yaw) and math.isfinite(pitch)):
            raise ValueError('camera mounting residuals must be finite')
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        residual = np.array([[cy*cp, -sy, -cy*sp], [sy*cp, cy, -sy*sp], [sp, 0., cp]])
        poses = []
        for size in ([side] if sizes is None else sizes):
            tag = matrix(measured)
            # ROBOTIS fits every square using the global side. For the same corners,
            # pose translation scales with side length in the lens frame.
            tag[:3, 3] *= size / self.cfg['marker_size']
            tag[:3, :] = residual @ tag[:3, :]
            poses.append(camera @ tag)
        return poses[0] if sizes is None else poses

    def choose_marker_size(self, room, sizes):
        """Tell apart same-ID prints (25 / 50 mm) by where the stopped LiDAR sees the box's backing face.

        A wrong side puts the tag at half or twice its distance on the same camera
        ray, so the face shelf_to_marker behind it lands where the scan has nothing.
        """
        station = self.cfg['stations'][room]
        scan = self.median_sweep(5)
        laser = self.wait(lambda: self.lookup('odom', scan.header.frame_id, stamp=scan.header.stamp),
                          3, f'{room} marker-side scan TF')
        points = scan_points(scan, laser)
        poses = self.wait(lambda: self.lookup_marker('odom', room, .5, sizes), 3, f'{room} marker after stopping')
        depth = station.get('shelf_to_marker') or 0.
        support = []
        for pose in poses:
            inward = marker_normal(pose)
            delta = points - (pose[:2, 3] - depth * inward)
            along, across = delta @ inward, delta @ np.array([-inward[1], inward[0]])
            support.append(int(np.sum((abs(along) < .03) & (abs(across) < .10))))
        order = np.argsort(support)[::-1]
        best, how = int(order[0]), f'LiDAR beams on the face {support}'
        if support[best] < 4 or 3 * support[order[1]] > support[best]:
            prior = station.get('marker_xy')
            if not prior:
                raise RuntimeError(f'{room}: cannot tell which printed side {sizes} m faces the robot '
                                   f'({how}); set stations.{room}.marker_size to the visible side')
            odom_from_map = self.wait(lambda: self.lookup('odom', 'map'), 2, 'localization')
            expected = point(odom_from_map, [*prior[:2], 0.])[:2]
            error = [float(np.linalg.norm(p[:2, 3] - expected)) for p in poses]
            best = int(np.argmin(error))
            if error[best] > .15 or sorted(error)[1] - error[best] < .10:
                raise RuntimeError(f'{room}: printed side {sizes} m undecided ({how}, '
                                   f'distance to marker_xy {np.round(error, 3).tolist()} m)')
            how += f'; map marker_xy {np.round(error, 3).tolist()} m'
        self.marker_choice[room] = sizes[best]
        self.get_logger().info(f'{room} marker side {sizes[best] * 1000:.0f} mm chosen ({how})')
        return poses[best]

    def fresh(self, stamp, seconds):
        age = self.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds
        return -0.2e9 <= age <= seconds * 1e9

    def laser(self, scan=None):
        scan = self.scan if scan is None else scan
        if (scan is None or not self.fresh(scan.header.stamp, 0.6)) and scan is self.scan \
                and not self.cfg.get('simulation', True):
            # 12-06 19:54 real: a hotspot stall (ping 0.4-0.8 s) failed DOCK_B at once. Stop and wait briefly.
            self.drive()
            gap = 2. + float(self.cfg.get('data_gap_wait', 8.))  # 12-12: ride out a Wi-Fi gap
            self.get_logger().warn(f'LiDAR stale; stopped and waiting up to {gap:g} s for a fresh scan')
            scan = self.wait(lambda: self.scan if self.scan is not None and self.fresh(
                self.scan.header.stamp, 0.6) else None, gap, 'fresh LiDAR')
        if scan is None or not self.fresh(scan.header.stamp, 0.6):
            raise RuntimeError('missing fresh LiDAR')
        t = self.lookup(BASE, scan.header.frame_id)
        if t is None:
            raise RuntimeError('missing LiDAR TF')
        return scan_points(scan, t)

    def median_sweep(self, count):
        """Stop, then take the per-beam median of fresh sweeps at rest."""
        self.drive()
        self.pause(.20)
        samples = []
        last = self.scan
        # At a flat shelf the minimum of dozens of noisy returns is biased
        # short. Keep the base still and take a per-beam median before moving.
        for _ in range(count):
            last = self.wait(lambda: self.scan if self.scan is not last and self.fresh(
                self.scan.header.stamp, .5) else None, 2., 'fresh stationary LiDAR sweep')
            samples.append(last.ranges)
        self.sweep_samples = samples
        filtered = copy(last)
        filtered.ranges = np.median(samples, axis=0).astype('float32').tolist()
        return filtered

    def stopped_scan(self, count):
        """At a raw short front return, stop first and remeasure each beam at rest."""
        return self.laser(self.median_sweep(count))

    def vision_request(self, active, target='', mode='', prompt=None, close=False):
        measure_width = active and not self.cfg['simulation'] and mode in ('sam', 'hybrid')
        request = dict(active=active, target=target, mode=mode, min_stamp_ns=self.request_stamp,
                       measure_width=measure_width, close=bool(close))
        if prompt is not None:  # segment the next frame at this pixel without an operator click
            request['prompt'] = [float(prompt[0]), float(prompt[1])]
        self.requests.publish(String(data=json.dumps(request)))

    def face_visible_start_marker(self):
        def bearing_tag():  # the bearing does not depend on the printed side
            found = self.lookup_marker(BASE, 'A', .25, [self.cfg['marker_size']])
            return None if found is None else found[0]

        tag = bearing_tag()
        if tag is None or tag[0, 3] <= 0:
            self.get_logger().info('Start front camera: A marker outside view, continuing to A viewing pose')
            return
        self.phase('START_ALIGN_A')
        deadline = time.monotonic() + 3.
        try:
            while tag is not None and tag[0, 3] > 0 and time.monotonic() < deadline:
                bearing = math.atan2(tag[1, 3], tag[0, 3])
                if abs(bearing) < .035:
                    break
                self.drive(0., np.clip(1.6 * bearing, -.32, .32))
                self.pause(.075)
                tag = bearing_tag()
        finally:
            self.drive()

    def find_marker(self, room):
        """From the viewing pose, look straight, then scan both edges without advancing."""
        origin = self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 2, 'stationary base')
        yaw0 = math.atan2(origin[1, 0], origin[0, 0])
        sizes = station_marker_size(self.cfg, room)
        choose = isinstance(sizes, tuple) and not self.cfg['simulation'] and room not in self.marker_choice
        try:
            # A narrow camera may need wider turns to cover the marked range.
            for k, offset in enumerate(self.cfg.get('marker_search', (0., .38, -.38, 0.))):
                # 12-07 real C: 0.65 s straight ahead is about one camera+tracker delay; look longer first.
                hold = 1.5 if k == 0 and not self.cfg['simulation'] else .65
                until = time.monotonic() + 6
                settled = None
                while time.monotonic() < until:
                    self.spin()
                    tag = self.lookup_marker('odom', room, .25, list(sizes) if choose else None)
                    if tag is not None:
                        if not self.cfg['simulation']:
                            self.centre_seen_marker(room, tag[0] if isinstance(tag, list) else tag)
                        return self.choose_marker_size(room, sizes) if choose else tag
                    base = self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 2, 'odometry during marker search')
                    delta = yaw0 + offset - math.atan2(base[1, 0], base[0, 0])
                    delta = math.atan2(math.sin(delta), math.cos(delta))
                    if abs(delta) < .035:
                        self.drive()
                        if settled is None:
                            settled = time.monotonic()
                        if time.monotonic() - settled > hold:
                            break
                    else:
                        self.drive(0., np.clip(1.8 * delta, -.32, .32))
                    self.pause(.06)
            raise RuntimeError(f'{room} marker not visible after looking straight and to both sides')
        finally:
            self.drive()

    def centre_seen_marker(self, room, tag):
        """Real kit: the ~4 Hz loop coasts 0.5-1 s past a marker first seen mid-turn (12-06 19:12 C,
        'timed out waiting for C marker after stopping'). Stop, then turn back to the odom pose
        where it was seen. Its bearing does not depend on the 25/50 mm size choice."""
        self.settle()
        base = self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 2, 'stationary base')
        rel = np.linalg.inv(base) @ tag
        bearing = math.atan2(rel[1, 3], rel[0, 3])
        if abs(bearing) > .03:
            residual = self.turn_by(bearing, .015)
            self.settle()
            self.get_logger().info(f'{room} marker seen mid-turn: turned back {bearing:+.3f} rad '
                                   f'(residual {residual:+.3f})')

    def settle(self, limit=2.):
        """Stop and wait until odometry holds still for 0.6 s (about two kit loop updates)."""
        self.drive()
        deadline = time.monotonic() + limit
        ref, since = None, time.monotonic()
        while time.monotonic() < deadline:
            self.pause(.1)
            odom = self.lookup('odom', BASE, fresh=.5)
            if odom is None:
                continue
            now = (odom[0, 3], odom[1, 3], math.atan2(odom[1, 0], odom[0, 0]))
            if (ref is None or abs(wrap(now[2] - ref[2])) > .002
                    or math.hypot(now[0] - ref[0], now[1] - ref[1]) > .001):
                ref, since = now, time.monotonic()
            elif time.monotonic() - since >= .6:
                return

    def turn_by(self, angle, tolerance, rate=None, lead=0.):
        """Turn in place by an angle measured with odometry; return the residual.

        rate (real only) raises the cruise rate of a long turn; the gain near the goal is unchanged.
        lead (s) subtracts the rotation commanded in the last `lead` seconds, which the ~3 Hz
        odometry does not show yet (12-07 sim of a 0.4-1.0 s lag: 2.45 rad in ~5-6 s at 0.6 rad/s,
        within 0.09 rad, against 12.6 s at the 0.2 rad/s cap that hit the 12 s limit at A).
        """
        odom = self.fresh_tf('odom', BASE, 'odometry')
        goal = math.atan2(odom[1, 0], odom[0, 0]) + angle
        delta = angle
        gain, cap = heading_gains(self.cfg)
        real = not self.cfg.get('simulation', True)
        top = float(rate) if (rate and real) else (cap * .8 if real else .32)
        lead = float(lead) if real else 0.
        sent = []
        deadline = time.monotonic() + (12 if real else 6)
        try:
            # On the real base the turn coasts after the stop command: wait for rest,
            # read the heading again and correct the overshoot.
            for _ in range(4 if real else 1):
                while time.monotonic() < deadline:
                    odom = self.fresh_tf('odom', BASE, 'odometry')
                    delta = wrap(goal - math.atan2(odom[1, 0], odom[0, 0]))
                    now = time.monotonic()
                    ahead = sum(w * (t1 - max(t0, now - lead))
                                for (t0, w), (t1, _) in zip(sent, sent[1:] + [(now, 0.)]) if t1 > now - lead) if lead else 0.
                    if abs(delta - ahead) < tolerance:
                        break
                    w = math.copysign(min(top, max(.05 if real else .06, gain * abs(delta - ahead))), delta - ahead)
                    self.drive(0., w)
                    sent.append((now, w))
                    self.pause(.06)
                if not real:
                    break
                self.settle()
                sent.clear()
                odom = self.fresh_tf('odom', BASE, 'odometry')
                delta = wrap(goal - math.atan2(odom[1, 0], odom[0, 0]))
                if abs(delta) < 1.5 * tolerance or time.monotonic() >= deadline:
                    break
        finally:
            self.drive()
        if not real:
            self.pause(.3)
        return delta

    def bearing(self, xy):
        """Turn that points the base axis at a mapped point, from the AMCL pose."""
        base = self.wait(lambda: self.lookup('map', BASE), 2, 'map pose')
        return base, wrap(math.atan2(xy[1] - base[1, 3], xy[0] - base[0, 3]) - math.atan2(base[1, 0], base[0, 0]))

    def face_leg(self, xy, previous, station):
        """After backing off a station, turn in place toward the first waypoint before Nav2.

        12-07 12:14 real A->C: 0.40 m back from A the base still faced the A stand (-120 deg); RPP turned
        only to within 45 deg and curved off toward it ('collision ahead' x22, two patience aborts, ~25 s).
        """
        fast = self.cfg.get('view_turn') or {}
        _, delta = self.bearing(xy)
        residual = self.turn_by(delta, float(self.cfg.get('leave_turn_tolerance', .15)),
                                fast.get('rate'), float(fast.get('lead', 0.)))
        self.get_logger().info(f'{previous}->{station}: turned {delta:+.3f} rad toward the first waypoint '
                               f'{list(xy)} (residual {residual:+.3f})')

    def face_point(self, xy, room='B', tolerance=.015, rate=None, lead=0.):
        """Turn in place so the camera axis passes through a mapped point (B shelf centre, A/C tag)."""
        _, delta = self.bearing(xy)
        residual = self.turn_by(delta, tolerance, rate, lead)
        self.get_logger().info(f'{room} view turned to the mapped {"shelf centre" if room == "B" else "tag"} '
                               f'(turn {delta:+.3f}, residual {residual:.3f} rad)')

    def correct_b_view(self, xy):
        """Remove the AMCL pose error before the single B frame.

        A stationary sweep is fitted to /map within 15 cm and 4.6 degrees of
        the AMCL pose. At about 1.2 m from the shelf, 1 degree of heading moves
        the view about 2 cm sideways; in Gazebo AMCL was 1-3 degrees off here.
        """
        def skip(reason):
            self.get_logger().warn(f'B view fit skipped: {reason}; keeping the AMCL heading')

        grid = self.map
        if grid is None:
            return skip('no /map received')
        q = grid.info.origin.orientation
        if abs(q.z) > 1e-3 or abs(q.x) > 1e-3 or abs(q.y) > 1e-3:
            return skip('rotated map origin')
        if self.map_field is None or self.map_field[0] is not grid:
            occupied = np.asarray(grid.data, np.int16).reshape(grid.info.height, grid.info.width) >= 65
            self.map_field = (grid, *distance_field(occupied, grid.info.resolution))
        _, field, cell = self.map_field
        origin = grid.info.origin.position.x, grid.info.origin.position.y
        scan = self.median_sweep(12)
        base_from_scan = self.lookup(BASE, scan.header.frame_id)
        map_from_scan = self.lookup('map', scan.header.frame_id)
        if base_from_scan is None or map_from_scan is None:
            return skip('missing LiDAR TF')
        ranges = np.asarray(scan.ranges, float)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        pts = np.c_[np.cos(angles[valid]), np.sin(angles[valid])] * ranges[valid, None]
        amcl = np.array([map_from_scan[0, 3], map_from_scan[1, 3], math.atan2(map_from_scan[1, 0], map_from_scan[0, 0])])
        # 12-06 12:43 and 19:04 real: AMCL heading was 13-14 deg off at B, beyond the 4.6 deg default.
        reach = tuple(self.cfg['stations']['B'].get('fit_reach', (.15, .08)))
        fitted, before, after, inside = match_scan(field, cell, origin, pts, amcl, reach=reach)
        if not inside:
            return skip(f'best fit at the edge of the search window ({(fitted - amcl).round(3)})')
        # Gazebo fits put 87-100 % of the returns on mapped walls. A scan scaled -5 %
        # against the map fitted at 68 % (view 1.65 deg off); skipping it left AMCL's 2.0 deg.
        if after < self.cfg['stations']['B'].get('fit_min_share', .60) or after + .02 < before:
            return skip(f'returns on mapped walls {before:.0%} -> {after:.0%}')
        # Base pose in the map from the fitted LiDAR pose.
        mount = math.atan2(base_from_scan[1, 0], base_from_scan[0, 0])
        yaw = fitted[2] - mount
        c, s = math.cos(yaw), math.sin(yaw)
        x = fitted[0] - (c * base_from_scan[0, 3] - s * base_from_scan[1, 3])
        y = fitted[1] - (s * base_from_scan[0, 3] + c * base_from_scan[1, 3])
        delta = wrap(math.atan2(xy[1] - y, xy[0] - x) - yaw)
        if self.cfg['stations']['B'].get('view_aim_objects') and not self.cfg.get('simulation', True):
            # 12-06 20:02 real: after the fit the mapped box centre put the box at the right edge of
            # the 28 deg view; with the bottle on the left the cup was out of frame (user photo).
            # Aim at the middle of the items the LiDAR sees in front of the back wall instead.
            fc, fs = math.cos(fitted[2]), math.sin(fitted[2])
            world = np.c_[fitted[0] + fc * pts[:, 0] - fs * pts[:, 1], fitted[1] + fs * pts[:, 0] + fc * pts[:, 1]]
            found = objects_bearing(world, (x, y), xy)
            limit = float(self.cfg['stations']['B'].get('view_aim_limit', .20))
            if found is None:
                self.get_logger().warn('B view: no LiDAR items in front of the back wall; aiming at the mapped centre')
            elif abs(found[0]) > limit:
                self.get_logger().warn(f'B view: LiDAR items at {found[0]:+.3f} rad (beyond {limit:.2f}); '
                                       'aiming at the mapped centre')
            else:
                delta = wrap(delta + found[0])
                self.get_logger().info(f'B view aims at {found[3]} LiDAR item returns spanning '
                                       f'[{found[1]:+.3f}, {found[2]:+.3f}] rad about the mapped centre '
                                       f'(aim {found[0]:+.3f} rad)')
        if self.cfg['stations']['B'].get('reset_amcl_after_fit'):
            # 12-06 19:25 real: the fit only turned the base; AMCL kept its 10 deg error and
            # steered the B->C leg into the divider ('collision ahead'). Reset AMCL first;
            # it then follows the turn below by odometry.
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            cov = [0.] * 36
            cov[0] = cov[7] = .02 ** 2
            cov[35] = .03 ** 2
            msg.pose.covariance = cov
            self.initial_pose.publish(msg)
            self.pause(1.)
            self.get_logger().info(f'B view fit sent to AMCL as /initialpose ({x:.3f}, {y:.3f}, {yaw:.4f})')
        residual = self.turn_by(delta, .008)
        moved = fitted - amcl
        self.get_logger().info(f'B view fitted to /map: base ({x:.3f}, {y:.3f}, {yaw:.4f}), AMCL off by '
                               f'({moved[0] * 100:+.1f}, {moved[1] * 100:+.1f}) cm, {wrap(moved[2]):+.4f} rad; returns on '
                               f'mapped walls {before:.0%} -> {after:.0%}; turned {delta:+.4f} rad, residual {residual:+.4f} rad')

    def relocalize(self, label, options):
        """Fit a stopped sweep to /map around the AMCL pose and send a good fit to AMCL.

        12-07 12:48 real A->C: the route ran about 0.23 m west of both waypoints (scan-to-map fit of
        the logged sweeps; 12:37 passed through them), so the planned path no longer matched the
        divider and obstacles around the base and RPP stopped with 'collision ahead' for 120 s.
        """
        def skip(reason):
            self.get_logger().warn(f'{label} AMCL fit skipped: {reason}')

        grid = self.map
        if grid is None:
            return skip('no /map received')
        if self.map_field is None or self.map_field[0] is not grid:
            occupied = np.asarray(grid.data, np.int16).reshape(grid.info.height, grid.info.width) >= 65
            self.map_field = (grid, *distance_field(occupied, grid.info.resolution))
        _, field, cell = self.map_field
        origin = grid.info.origin.position.x, grid.info.origin.position.y
        scan = self.median_sweep(int(options.get('scans', 5)))
        base_from_scan = self.lookup(BASE, scan.header.frame_id)
        map_from_scan = self.lookup('map', scan.header.frame_id)
        if base_from_scan is None or map_from_scan is None:
            return skip('missing LiDAR TF')
        ranges = np.asarray(scan.ranges, float)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= max(scan.range_min, .12)) & (ranges <= 3.5)
        pts = np.c_[np.cos(angles[valid]), np.sin(angles[valid])] * ranges[valid, None]
        amcl = np.array([map_from_scan[0, 3], map_from_scan[1, 3], math.atan2(map_from_scan[1, 0], map_from_scan[0, 0])])
        fitted, before, after, inside = match_scan(field, cell, origin, pts, amcl, reach=tuple(options.get('reach', (.30, .20))))
        moved = fitted - amcl
        text = (f'({moved[0] * 100:+.1f}, {moved[1] * 100:+.1f}) cm, {wrap(moved[2]):+.3f} rad; '
                f'returns on mapped walls {before:.0%} -> {after:.0%}')
        if not inside:
            return skip(f'best fit at the edge of the search window {text}')
        if after < float(options.get('min_share', .60)) or after + .02 < before:
            return skip(text)
        mount = math.atan2(base_from_scan[1, 0], base_from_scan[0, 0])
        yaw = fitted[2] - mount
        c, s = math.cos(yaw), math.sin(yaw)
        x = fitted[0] - (c * base_from_scan[0, 3] - s * base_from_scan[1, 3])
        y = fitted[1] - (s * base_from_scan[0, 3] + c * base_from_scan[1, 3])
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.] * 36
        cov[0] = cov[7] = .02 ** 2
        cov[35] = .03 ** 2
        msg.pose.covariance = cov
        self.initial_pose.publish(msg)
        self.pause(float(options.get('settle', 1.)))
        self.get_logger().info(f'{label} AMCL fit sent as /initialpose ({x:.3f}, {y:.3f}, {yaw:.3f}); AMCL was off by {text}')

    def read_bench_marker(self, marker_id):
        """Measure the fixture in odom from three new image-time transforms, with the base stopped."""
        side = ((self.cfg.get('stations') or {}).get('B') or {}).get('marker_size') or self.cfg['marker_size']
        detector = BenchMarker(self.cfg['family'], marker_id, side, self.info,
                               float(self.cfg.get('camera_yaw') or 0.), float(self.cfg.get('camera_pitch') or 0.))
        topic = self.cfg['camera_info'].rsplit('/', 1)[0] + '/image_raw/compressed'
        images = deque(maxlen=4)
        subscription = self.create_subscription(CompressedImage, topic, images.append, qos_profile_sensor_data)

        last_ns = self.get_clock().now().nanoseconds
        samples = deque(maxlen=3)

        def read():
            nonlocal last_ns
            if not images:
                return None
            msg = images[0]
            stamp = msg.header.stamp
            ns = Time.from_msg(stamp).nanoseconds
            if ns <= last_ns or ns > self.get_clock().now().nanoseconds or not self.fresh(stamp, .5):
                images.popleft()
                return None
            camera = self.lookup('odom', 'camera_rgb_frame', stamp=stamp)
            if camera is None:
                return None
            images.popleft()
            last_ns = ns
            gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE) if len(msg.data) else None
            pose = detector.read(gray)
            if pose is None:
                samples.clear()
                return None
            centre, direction = pose
            inward = (camera[:3, :3] @ direction)[:2]
            if np.linalg.norm(inward) < .85:
                samples.clear()
                return None
            samples.append((point(camera, centre), inward / np.linalg.norm(inward)))
            if len(samples) < 3:
                return None
            centres, normals = (np.array(x) for x in zip(*samples))
            centre, normal = np.median(centres, axis=0), normals.mean(axis=0)
            if (np.linalg.norm(centres - centre, axis=1).max() > .025 or
                    np.linalg.norm(normals - normal, axis=1).max() > .06):
                return None
            return centre, normal / np.linalg.norm(normal)

        try:
            return self.wait(read, 6., f'three fresh, consistent images of the B face ID {marker_id} on {topic}')
        finally:
            self.destroy_subscription(subscription)

    def bench_align_marker(self, marker_id):
        """Turn in place to the B fixture face before requesting the operator's SAM frame."""
        def alignment(centre, normal):
            base = self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 2, 'bench odometry')
            delta = centre[:2] - base[:2, 3]
            ray = math.atan2(delta[1], delta[0])
            face = math.atan2(normal[1], normal[0])
            if abs(wrap(ray - face)) > .12:
                raise RuntimeError('B marker is off the face normal; start directly in front of the B box')
            return wrap(face - math.atan2(base[1, 0], base[0, 0]))

        self.drive()
        centre, normal = self.read_bench_marker(marker_id)
        correction = alignment(centre, normal)
        if abs(correction) > .4:
            raise RuntimeError('B face is outside the bench viewing angle; reposition before a new attempt')
        if abs(correction) > .04:
            self.turn_by(correction, .018)
        # The second measurement must postdate settling, even for a zero turn.
        final_centre, final_normal = self.read_bench_marker(marker_id)
        remaining = alignment(final_centre, final_normal)
        if abs(remaining) > .08 or np.linalg.norm(final_centre - centre) > .04:
            raise RuntimeError('B marker position or face yaw disagrees after the bench alignment')
        self.b_view_marker = final_centre, final_normal
        self.get_logger().info(f'B bench ID {marker_id} confirmed in new images; face yaw error {remaining:+.3f} rad')

    def course_b_marker(self, marker_id):
        """At the B viewing pose, measure the box face from its marker before the SAM frame.

        The marker sets the approach direction and the face the low box presents
        below the LiDAR. The mapped box only bounds it against a wrong tag.
        """
        station = self.cfg['stations']['B']
        face, inward = self.read_bench_marker(marker_id)
        odom_from_map = self.wait(lambda: self.lookup('odom', 'map'), 2, 'localization')
        yaw = self.cfg['rooms']['B'][2]
        expected = odom_from_map[:2, :2] @ np.array([math.cos(yaw), math.sin(yaw)])
        turned = math.acos(float(np.clip(inward @ expected, -1., 1.)))
        if turned > .35:
            raise RuntimeError(f'B marker ID {marker_id} face is {turned:.2f} rad from the mapped B approach')
        if station.get('view_point'):
            mapped = point(odom_from_map, [*station['view_point'][:2], 0.])[:2]
            if np.linalg.norm(face[:2] - mapped) > .30:
                raise RuntimeError(f'B marker ID {marker_id} is {np.linalg.norm(face[:2] - mapped):.2f} m '
                                   'from the mapped B box centre')
        self.b_view_marker = face, inward
        self.get_logger().info(f'B marker ID {marker_id} face in odom {face.round(3)}, '
                               f'{turned:.3f} rad from the mapped approach')

    def check_face_normal(self, room, station, normal):
        """Replace a tag orientation that disagrees grossly with the mapped box face.

        12-07 Gazebo, A box shifted +10 cm: the 25 mm tag seen obliquely gave an inward direction
        41 deg off the box face. Docking only blends later readings within ~13 deg of the first, so
        the base approached askew and found no support in front (A skipped). The A/C boxes move
        sideways along their tape and do not turn, so stations.<room>.face_yaw (map, inward) bounds it.
        """
        yaw = station.get('face_yaw')
        if yaw is None or self.at_b:
            return normal
        odom_from_map = self.wait(lambda: self.lookup('odom', 'map'), 2, 'localization')
        expected = odom_from_map[:2, :2] @ np.array([math.cos(float(yaw)), math.sin(float(yaw))])
        expected /= np.linalg.norm(expected)
        angle = math.acos(float(np.clip(normal @ expected, -1., 1.)))
        limit = float(self.cfg.get('marker_normal_limit', .40))
        if angle > limit:
            self.get_logger().warn(f'{room} tag direction {math.degrees(angle):.0f} deg off the mapped face '
                                   f'(limit {math.degrees(limit):.0f}); approaching along the mapped face direction')
            return expected
        return normal

    def observe(self, room, target, mode):
        station = self.cfg['stations'][room]
        if room != 'B':
            if not self.at_b and not self.cfg['simulation'] and station.get('view_point'):
                # 12-07 real A/C: Nav2 stopped up to ~30 deg off the tag (yaw tolerance), so the
                # marker search swept for 8-24 s. Turn to the mapped tag first.
                # 12-07 00:56: 0.2 rad/s took 13-14 s for the 1.9-2.5 rad turns; find_marker centres the tag after.
                fast = self.cfg.get('view_turn') or {}
                self.face_point(station['view_point'], room, float(fast.get('tolerance', .015)),
                                fast.get('rate'), float(fast.get('lead', 0.)))
            t = self.find_marker(room)
            center, normal = t[:3, 3], marker_normal(t)
            normal = self.check_face_normal(room, station, normal)
            if station.get('use_shelf_normal'):
                # The tag gives the target position. For a flush mount,
                # the longer shelf face gives a less noisy direction of approach.
                scan = self.wait(lambda: self.scan if self.scan is not None and
                                 self.fresh(self.scan.header.stamp, .5) else None, 2, 'shelf scan')
                laser = self.wait(lambda: self.lookup('odom', scan.header.frame_id, stamp=scan.header.stamp),
                                  3, 'shelf scan-time TF')
                odom_from_map = self.wait(lambda: self.lookup('odom', 'map'), 2, 'localization')
                yaw = self.cfg['rooms'][room][2]
                approach = odom_from_map[:2, :2] @ [math.cos(yaw), math.sin(yaw)]
                face = shelf_normal(scan_points(scan, laser), center[:2], approach)
                if face is not None:
                    normal = face
        else:
            if not self.at_b and station.get('view_point'):
                self.face_point(station['view_point'])
                if station.get('fit_view_pose', True):
                    self.correct_b_view(station['view_point'])
            if not self.at_b and self.bench_marker_id is not None:
                self.course_b_marker(self.bench_marker_id)
            self.pixel = None
            self.request_stamp = self.get_clock().now().nanoseconds
            self.vision_scans = [self.scan] if self.scan is not None else []
            self.vision_request(True, target, mode)
            self.wait(lambda: self.pixel is not None and self.info is not None, 70, 'AI pixel')
            stamp = self.pixel.header.stamp
            image_ns = Time.from_msg(stamp).nanoseconds
            self.wait(lambda: bool(self.vision_scans) and
                      Time.from_msg(self.vision_scans[-1].header.stamp).nanoseconds >= image_ns,
                      2, 'LiDAR sweep at image time')
            scan = min(self.vision_scans, key=lambda s: abs(Time.from_msg(s.header.stamp).nanoseconds - image_ns))
            delta = (Time.from_msg(scan.header.stamp).nanoseconds - image_ns) / 1e9
            if abs(delta) > .25:
                raise RuntimeError(f'no LiDAR sweep near the selected image ({delta:.2f} s)')
            camera = self.wait(lambda: self.lookup('odom', 'camera_rgb_frame', stamp=stamp), 3, 'image-time camera TF')
            laser = self.wait(lambda: self.lookup('odom', scan.header.frame_id, stamp=scan.header.stamp),
                              3, 'scan-time LiDAR TF')
            uv = self.pixel.point.x, self.pixel.point.y
            # Measured camera mounting yaw (left positive); the description assumes 0.
            yaw = float(self.cfg.get('camera_yaw') or 0.)
            pitch = float(self.cfg.get('camera_pitch') or 0.)
            points = scan_points(scan, laser)
            # Keep the ray: close-range LiDAR later moves the target along it.
            self.b_ray = pixel_ray(uv, self.info, camera, yaw, pitch)
            self.b_width_bounds = None
            self.b_scan_hit = self.b_arc_hit = False
            self.b_close_clicked = False
            self.b_marker_axis = None
            self.b_camera_depth = False
            self.b_target, self.b_mode = target, mode
            diameter = station.get('sam_diameter_range', {}).get(target)
            if not self.cfg['simulation'] and mode in ('sam', 'hybrid'):
                if not diameter:
                    raise ValueError(f'measure B.sam_diameter_range.{target} for this object')
                self.b_width_bounds = silhouette_range(uv, self.pixel.point.z, diameter, self.info, camera, yaw, pitch)
            offset = station.get('marker_to_object', {}).get(target)
            if self.b_width_bounds and self.b_view_marker is not None and offset is not None:
                face, normal = self.b_view_marker
                center = ray_on_face(*self.b_ray, face[:2], normal, offset)
                if not in_silhouette_range(center, self.b_ray[0], self.b_width_bounds):
                    raise RuntimeError('bench marker depth disagrees with the selected physical object width')
                self.b_marker_axis = center.copy()
                self.b_marker_offset = offset
            elif self.b_width_bounds and station.get('shelf_to_object') is None and station.get('camera_depth'):
                # No marker and no wall offset: the mask width gives a first range
                # (about +-7 % here); the stand-off repeats it at close range.
                origin, ray = self.b_ray
                center = origin + ray * (np.mean(self.b_width_bounds) / np.linalg.norm(ray[:2]))
                normal = self.b_wall_normal(uv, camera, points, yaw, pitch)
                self.b_camera_depth = True
                if station.get('item_row_depth') and not self.cfg['simulation']:
                    # 12-06 21:10 real: the clear bottle's far mask width put the target several cm short
                    # along a slanted ray, i.e. beside the bottle; the robot docked between bottle and cup.
                    # The items stand side by side on the box: take the depth from the LiDAR item row.
                    row = item_row_face(points, origin, ray, normal)
                    if row is None:
                        self.get_logger().warn('B item row not found by LiDAR; keeping the mask-width range')
                    else:
                        on_row = ray_on_face(origin, ray, row[0], normal, float(station.get('item_row_offset', .02)))
                        along = float(np.linalg.norm(on_row[:2] - origin[:2]))
                        width_along = float(np.mean(self.b_width_bounds))
                        if self.close_range_ok(along, self.b_width_bounds):
                            center = on_row
                            lo, hi = self.b_width_bounds
                            self.b_width_bounds = (min(lo, along - .03), max(hi, along + .03))
                            self.get_logger().info(f'B range from the LiDAR item row ({row[2]} returns): {along:.3f} m '
                                                   f'(mask width {width_along:.3f} m)')
                        elif (self.b_target in station.get('scan_relocate_targets', ())
                              and along < self.b_width_bounds[0]):
                            # 12-06 22:31 real map: the click on the printed paper cup masked only the
                            # printed picture (332 px), so the width range read 2.2-3.0 m against a 1.30 m
                            # item row and the robot drove at a point past the box. A mask narrower than
                            # the opaque cup cannot be right; take the item row and let the cup's own
                            # LiDAR arc place it at the stand-off.
                            self.get_logger().warn(f'B mask width range {np.round(self.b_width_bounds, 3).tolist()} m '
                                                   f'lies beyond the LiDAR item row {along:.3f} m (mask narrower than '
                                                   f'the {self.b_target}, e.g. its printed picture); using the item row')
                            center = on_row
                            self.b_width_bounds = (along - .05, along + .05)
                        else:
                            self.get_logger().warn(f'B LiDAR item row range {along:.3f} m disagrees with the mask width '
                                                   f'{np.round(self.b_width_bounds, 3).tolist()} m; keeping the width')
            else:
                center, normal = object_at_pixel(uv, self.info, camera, points, station['shelf_to_object'], yaw, pitch)
            self.b_scan_radius = station.get('scan_target_radius', {}).get(target)
            self.b_fit_lateral = target in station.get('fit_scan_lateral', [])
            if self.b_scan_radius:
                # The box is below the scan plane. A narrow return on the selected
                # bearing belongs to the payload, while the long wall gives only a prior.
                prior = center
                if self.b_width_bounds:
                    origin, ray = self.b_ray
                    prior = origin + ray * (np.mean(self.b_width_bounds) / np.linalg.norm(ray[:2]))
                measured = scan_target_on_ray(points, *self.b_ray, prior, self.b_scan_radius,
                                              background_gap=station.get('scan_background_gap', .075),
                                              background_max=station.get('scan_background_max', .30))
                if measured is not None and in_silhouette_range(measured, self.b_ray[0], self.b_width_bounds):
                    center = measured
                if not self.at_b:
                    odom_from_map = self.wait(lambda: self.lookup('odom', 'map'), 2, 'localization')
                    inward = self.cfg['rooms']['B'][2]
                    normal = odom_from_map[:2, :2] @ np.array([math.cos(inward), math.sin(inward)])
                    normal /= np.linalg.norm(normal)
            if self.b_view_marker is not None:
                normal = self.b_view_marker[1].copy()
            if not in_silhouette_range(center, self.b_ray[0], self.b_width_bounds):
                raise RuntimeError(f'B scan/shelf disagrees with SAM diameter range {self.b_width_bounds} m; stayed at observation')
            self.get_logger().info(f'B image / LiDAR stamp difference {delta:.3f} s')
            self.vision_scans.clear()
            self.vision_request(False)
        self.get_logger().info(f'{room} observation in odom={center.round(4)} inward={normal.round(3)}')
        if room == 'B':
            self.mark_yaw()
        return center, normal

    def drive(self, linear=0., angular=0.):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(linear), float(angular)
        self.vel.publish(cmd)

    def refine_b(self, center, normal, pts, t, window, label):
        """Move the B target along its camera ray onto the face measured at close range.

        The first estimate used a LiDAR line about 1.2 m away, where the LDS-01
        is specified to ±5 %. Here the same face is 0.2-0.4 m away (±15 mm).
        pts is a stationary sweep in base and t the matching base <- odom.
        """
        self.correct_yaw(center, normal, label)
        depth = self.cfg['stations']['B'].get('shelf_to_object')
        bounds = getattr(self, 'b_width_bounds', None)
        anchor = getattr(self, 'b_marker_axis', None)
        # The original marker/SAM intersection is only a consistency bound.
        # Each accepted correction below must come from this stationary stop.
        def check_anchor(moved):
            if anchor is not None and np.linalg.norm(moved[:2] - anchor[:2]) > .040:
                raise RuntimeError(f'B {label}: new target is over 4 cm from the original bench marker/SAM target')

        odom = np.linalg.inv(t)
        world = pts @ odom[:2, :2].T + odom[:2, 3]
        station = self.cfg['stations']['B']
        if (getattr(self, 'b_scan_radius', None) and not self.cfg.get('simulation', True)
                and self.b_target in station.get('scan_relocate_targets', ())):
            # 12-06 21:32 real cup: docked 7 cm right of the cup (user photo). The direct scan only
            # looks 2.5 cm either side of the far click ray, so it never saw the cup. Fit the
            # opaque cup's own LiDAR arc beside the target and dock on that instead.
            found = scan_round_near(world, *self.b_ray, center, self.b_scan_radius,
                                    half_width=float(station.get('scan_relocate_half_width', .10)),
                                    depth_window=window + .02,
                                    background_gap=station.get('scan_background_gap', .075),
                                    background_max=station.get('scan_background_max', .30))
            if found is not None:
                xy, aside, along, count = found
                shift = float(np.linalg.norm(xy - center[:2]))
                self.get_logger().info(f'B {label}: LiDAR arc of the {self.b_target} ({count} returns) moved the target '
                                       f'{aside * 100:+.1f} cm sideways, {along * 100:+.1f} cm along the far ray')
                center[:2] = xy
                self.b_scan_hit = self.b_arc_hit = True
                return shift
            self.get_logger().info(f'B {label}: no LiDAR arc of the {self.b_target} within '
                                   f'{float(station.get("scan_relocate_half_width", .10)) * 100:.0f} cm of the target')
        if getattr(self, 'b_scan_radius', None):
            moved = scan_target_on_ray(world, *self.b_ray, center, self.b_scan_radius,
                                       fit_lateral=self.b_fit_lateral,
                                       background_gap=self.cfg['stations']['B'].get('scan_background_gap', .075),
                                       background_max=self.cfg['stations']['B'].get('scan_background_max', .30))
            if anchor is not None and moved is not None:
                if not in_silhouette_range(moved, self.b_ray[0], bounds):
                    raise RuntimeError(f'B {label}: new target scan is outside the selected SAM diameter range')
                check_anchor(moved)
            # 12-06 20:30 real cup: the second stop's direct scan fell just outside the far
            # mask-width interval (no margin) and the approach failed. Use the close-range margin.
            agrees = (moved is not None and (in_silhouette_range(moved, self.b_ray[0], bounds) or (
                bounds and not self.cfg.get('simulation', True)
                and self.close_range_ok(float(np.linalg.norm(moved[:2] - self.b_ray[0][:2])), bounds))))
            if moved is not None and not agrees:
                self.get_logger().info(f'B {label}: direct scan range '
                                       f'{np.linalg.norm(moved[:2] - self.b_ray[0][:2]):.3f} m vs far interval '
                                       f'{np.round(bounds, 3).tolist() if bounds else None} m')
            if agrees:
                shift = float(np.linalg.norm(moved[:2] - center[:2]))
                if shift > window + .02:
                    raise RuntimeError(f'B {label}: target scan disagrees by {shift:.3f} m')
                center[:] = moved
                self.b_scan_hit = True
                self.get_logger().info(f'B {label} direct target scan: corrected range by {shift * 100:.1f} cm')
                if (label == 'stand-off' and not self.cfg.get('simulation', True)
                        and self.b_target in self.cfg['stations']['B'].get('close_centre_targets', ())):
                    shift += self.centre_on_close_mask(center, label)
                return shift
            if (moved is None and getattr(self, 'b_scan_hit', False) and not self.cfg.get('simulation', True)
                    and self.b_target in self.cfg['stations']['B'].get('close_centre_targets', ())):
                # 12-06 20:53 real cup: the second stand-off scan lost the cup arc; the camera
                # fallback cannot range a cup whose rim leaves the close frame. Keep the last scan target.
                self.get_logger().info(f'B {label}: direct return missing; keeping the earlier direct scan target')
                return 0.
            if bounds is None:
                raise RuntimeError(f'B {label}: no distinct target return on selected camera ray')
            self.get_logger().info(f'B {label}: direct return missing or inconsistent with SAM diameter; checking support')
        if getattr(self, 'b_camera_depth', False):
            reading = self.near_b_camera(t, label, center)
            if reading is None:
                return 0.
            moved, near_bounds, near_ray, reach = reading
            shift = float(np.linalg.norm(moved[:2] - center[:2]))
            along = float(np.linalg.norm(moved[:2] - self.b_ray[0][:2]))
            # 12-06 17:10 real: a clear bottle's far mask reads a few px wide (0.731 m vs [0.605, 0.699]).
            if bounds and not self.close_range_ok(along, bounds):
                raise RuntimeError(f'B {label}: close SAM 2 range {along:.3f} m is outside the earlier '
                                   f'interval {np.round(bounds, 3).tolist()} m')
            if shift > window + .02:
                raise RuntimeError(f'B {label}: close SAM 2 range moved the target {shift:.3f} m')
            center[:] = moved
            # The close ray and interval replace the far ones for the rest of the approach.
            self.b_ray, self.b_width_bounds = near_ray, near_bounds
            self.b_near_pose = np.linalg.inv(t)
            self.get_logger().info(f'B {label}: close SAM 2 range {np.round(near_bounds, 3).tolist()} m '
                                   f'at {reach:.3f} m, target moved {shift * 100:.1f} cm')
            return shift
        fit = None if depth is None else face_line(world, center[:2] - depth * normal, normal,
                                                   half_width=.12, half_depth=window)
        if fit is None and anchor is not None:
            reading = self.near_b_marker(t, label)
            if reading is None:
                return 0.
            face, inward, reach = reading
            first_face, first_normal = self.b_view_marker
            if np.linalg.norm(face - first_face) > .040 or inward @ first_normal < math.cos(.20):
                raise RuntimeError(f'B {label}: freshly measured marker position or face direction disagrees')
            moved = ray_on_face(*self.b_ray, face[:2], inward, self.b_marker_offset)
            if not in_silhouette_range(moved, self.b_ray[0], bounds):
                raise RuntimeError(f'B {label}: freshly measured marker disagrees with SAM diameter range')
            check_anchor(moved)
            shift = float(np.linalg.norm(moved[:2] - center[:2]))
            if shift > window + .02:
                raise RuntimeError(f'B {label}: fresh bench marker correction is {shift:.3f} m')
            center[:] = moved
            normal[:] = inward
            # A print-scale error grows with range: about 4 % of the lens distance,
            # plus the object's placement behind the face. A close reading replaces
            # the wide far silhouette interval for the rest of the approach.
            if bounds:
                along = float(np.linalg.norm(moved[:2] - self.b_ray[0][:2]))
                spread = .006 + .04 * reach
                self.b_width_bounds = (max(bounds[0], along - spread), min(bounds[1], along + spread))
            self.b_near_face = face, inward, np.linalg.inv(t)
            self.get_logger().info(f'B {label}: fresh marker ID {self.bench_marker_id} at {reach:.3f} m, '
                                   f'target moved {shift * 100:.1f} cm')
            return shift
        reason = None
        if fit is None:
            reason = 'no supported face'
        elif fit['normal'] @ normal < math.cos(.20):
            reason = f'face turned by {math.acos(min(1., fit["normal"] @ normal)):.3f} rad'
        elif anchor is not None and fit['normal'] @ self.b_view_marker[1] < math.cos(.20):
            reason = 'measured support face disagrees with the original bench marker direction'
        else:
            try:
                moved = ray_on_face(*self.b_ray, fit['point'], fit['normal'], depth)
            except ValueError as exc:
                moved, reason = None, str(exc)
            if moved is not None:
                check_anchor(moved)
                shift = float(np.linalg.norm(moved[:2] - center[:2]))
                tangent = np.array([-fit['normal'][1], fit['normal'][0]])
                span = (fit['inliers'] - moved[:2]) @ tangent
                if not in_silhouette_range(moved, self.b_ray[0], bounds):
                    reason = 'face lies outside the selected SAM diameter range'
                elif shift > window + .02:
                    reason = f'correction {shift:.3f} m'
                elif span.min() > .01 or span.max() < -.01:
                    reason = 'target beside the measured face'
        if reason:
            if bounds:
                raise RuntimeError(f'B {label} could not confirm the selected object distance: {reason}')
            self.get_logger().warn(f'B {label} remeasure kept the previous target: {reason}')
            return None
        center[:] = moved
        normal[:] = fit['normal']
        self.get_logger().info(f'B {label} remeasure: {len(fit["inliers"])} beams, residual '
                               f'{fit["residual"] * 1000:.1f} mm, target moved {shift * 100:.1f} cm')
        return shift

    def near_b_marker(self, t, label):
        """Read the B face again at a stationary stop.

        The marker sits near the box centre, beside the selected object, so at
        the stand-off it lies outside the 28 degree view: turn in place to it and
        back. Closer than 10 cm the print overfills the frame; there the last
        reading from this approach is kept, carried by a short odometry drive.
        Returns (face, inward, lens distance) or None for the carried reading.
        """
        # The latest close reading, once there is one, bounds the turn better than the far one.
        face0, inward0 = (getattr(self, 'b_near_face', None) or self.b_view_marker)[:2]
        x, y = point(t, face0)[:2]
        axle_to_face = float(np.array([x, y]) @ (t[:2, :2] @ inward0))
        reach = axle_to_face - CAMERA_X
        if reach < .10:
            carried = getattr(self, 'b_near_face', None)
            if carried is None:
                raise RuntimeError(f'B {label}: marker inside the camera near limit and no stand-off reading')
            travel = float(np.linalg.norm(np.linalg.inv(t)[:2, 3] - carried[2][:2, 3]))
            if travel > .22:
                raise RuntimeError(f'B {label}: last marker reading is {travel:.3f} m of odometry behind')
            self.get_logger().info(f'B {label}: marker too close to read; keeping the stand-off reading '
                                   f'carried {travel * 100:.1f} cm by odometry')
            return None
        turn = 0.
        for _ in range(4):  # point the lens, not the axle, at the tag
            turn = math.atan2(y - CAMERA_X * math.sin(turn), x - CAMERA_X * math.cos(turn))
        turned = 0.
        if abs(turn) > .10:
            if axle_to_face - math.hypot(self.cfg['front_x'], .155) < .03:
                raise RuntimeError(f'B {label}: marker outside the view and the box too close to turn')
            # Corners sweep circles about the axle: front and rear radii differ.
            pts = self.laser()
            body = ((pts[:, 0] > self.cfg['rear_x']) & (pts[:, 0] < self.cfg['front_x'])
                    & (abs(pts[:, 1]) < .155))
            swept = np.where(pts[:, 0] > 0, math.hypot(self.cfg['front_x'], .155),
                             math.hypot(self.cfg['rear_x'], .155)) + .02
            blocked = (np.hypot(pts[:, 0], pts[:, 1]) < swept) & ~body
            if np.any(blocked):
                raise RuntimeError(f'B {label}: LiDAR return {np.round(pts[blocked][0], 3)} m inside the '
                                   'turning circle; not turning to the marker')
            self.get_logger().info(f'B {label}: turning {turn:+.3f} rad to marker ID {self.bench_marker_id}')
            turned = turn - self.turn_by(turn, .02)
        try:
            face, inward = self.read_bench_marker(self.bench_marker_id)
        finally:
            if turned:
                self.turn_by(-turned, .015)
        return face, inward, reach

    def b_wall_normal(self, uv, camera, points, yaw, pitch):
        """Approach direction from the wall behind the low B box, else the mapped B pose (bench: current heading)."""
        if self.at_b:
            base = self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 2, 'bench odometry')
            mapped = base[:2, 0] / np.linalg.norm(base[:2, 0])
        else:
            odom_from_map = self.wait(lambda: self.lookup('odom', 'map'), 2, 'localization')
            heading = self.cfg['rooms']['B'][2]
            mapped = odom_from_map[:2, :2] @ np.array([math.cos(heading), math.sin(heading)])
        try:
            _, wall = object_at_pixel(uv, self.info, camera, points, 0., yaw, pitch)
        except ValueError as exc:
            self.get_logger().warn(f'B wall line not found ({exc}); approaching along the mapped B heading')
            return mapped
        if wall @ mapped < math.cos(.35):
            self.get_logger().warn('B wall line differs from the mapped B heading by over 0.35 rad; using the map')
            return mapped
        return wall

    def project_odom(self, xyz):
        """Pixel of an odom point in the current (stationary) camera frame."""
        camera = self.wait(lambda: self.lookup('odom', 'camera_rgb_frame'), 2, 'camera transform')
        yaw, pitch = float(self.cfg.get('camera_yaw') or 0.), float(self.cfg.get('camera_pitch') or 0.)
        left = np.array([-math.sin(yaw), math.cos(yaw), 0.])
        forward = np.array([math.cos(yaw)*math.cos(pitch), math.sin(yaw)*math.cos(pitch), math.sin(pitch)])
        up = np.cross(forward, left)
        nominal = (np.asarray(xyz, float) - camera[:3, 3]) @ camera[:3, :3]
        optical = np.array([[-nominal @ left, -nominal @ up, nominal @ forward]])
        if optical[0, 2] <= 0:
            return None
        return cv2.projectPoints(optical, np.zeros(3), np.zeros(3), np.array(self.info.k).reshape(3, 3),
                                 np.asarray(self.info.d))[0].reshape(2)

    def close_range_ok(self, along, bounds):
        """Whether a close SAM 2 range along the far ray agrees with the far mask-width interval."""
        station = self.cfg['stations']['B']
        # 12-06 17:10 real: a clear bottle's far mask reads a few px wide (0.731 m vs [0.605, 0.699]).
        margin = float(station.get('close_range_margin', .01))
        margin = max(margin, float(station.get('close_range_fraction', 0.)) * bounds[1])
        return bounds[0] - margin <= along <= bounds[1] + margin

    def close_mask_along(self, diameter):
        """Range of the last full close mask, measured along the far observation ray."""
        stamp = self.pixel.header.stamp
        camera = self.wait(lambda: self.lookup('odom', 'camera_rgb_frame', stamp=stamp), 3, 'close image-time camera TF')
        yaw, pitch = float(self.cfg.get('camera_yaw') or 0.), float(self.cfg.get('camera_pitch') or 0.)
        uv = self.pixel.point.x, self.pixel.point.y
        bounds = silhouette_range(uv, self.pixel.point.z, diameter, self.info, camera, yaw, pitch)
        ray = pixel_ray(uv, self.info, camera, yaw, pitch)
        moved = ray[0] + ray[1] * (np.mean(bounds) / np.linalg.norm(ray[1][:2]))
        return float(np.linalg.norm(moved[:2] - self.b_ray[0][:2]))

    def centre_on_close_mask(self, center, label):
        """Re-aim the B target sideways at the close SAM 2 mask centre; the LiDAR range is kept.

        12-06 20:40 real cup: the direct scan corrects only the range along the far click ray,
        and the gripper went in about 1.3 cm right of the cup, pushed it with the left finger
        and knocked it over. The bottle is centred from its close mask; do the same here.
        """
        lift = self.cfg['stations']['B'].get('surface_height')
        prompt = self.project_odom([*center[:2], lift + .030 if lift else center[2]])
        if (prompt is None or not 8 <= prompt[0] < self.info.width - 8
                or not 8 <= prompt[1] < self.info.height - 8):
            self.get_logger().warn(f'B {label}: target outside the close view (pixel {prompt}); keeping the scan target')
            return 0.
        self.pixel = None
        self.request_stamp = self.get_clock().now().nanoseconds
        self.vision_request(True, self.b_target, self.b_mode, prompt)
        try:
            self.wait(lambda: self.pixel is not None, 10, 'automatic close SAM 2 centre')
        except RuntimeError as exc:
            self.get_logger().warn(f'B {label}: {exc}; keeping the scan target')
            return 0.
        finally:
            self.vision_request(False)
        reply = self.pixel.point
        if -2.5 <= reply.z < 0:  # -1 cut by a side edge, -2 no single mask; -3 is the column only
            self.get_logger().warn(f'B {label}: close mask cut or missing (prompt column {prompt[0]:.0f}); '
                                   'keeping the scan target')
            return 0.
        stamp = self.pixel.header.stamp
        camera = self.wait(lambda: self.lookup('odom', 'camera_rgb_frame', stamp=stamp), 3, 'close image-time camera TF')
        yaw, pitch = float(self.cfg.get('camera_yaw') or 0.), float(self.cfg.get('camera_pitch') or 0.)
        origin, ray = pixel_ray((reply.x, reply.y), self.info, camera, yaw, pitch)
        reach = float(np.linalg.norm(center[:2] - origin[:2]))
        moved = origin[:2] + ray[:2] / np.linalg.norm(ray[:2]) * reach
        shift = float(np.linalg.norm(moved - center[:2]))
        if shift > .035:
            self.get_logger().warn(f'B {label}: close mask centre {shift * 100:.1f} cm from the scan target '
                                   f'(prompt column {prompt[0]:.0f}, mask centre {reply.x:.0f}); keeping the scan target')
            return 0.
        center[:2] = moved
        self.get_logger().info(f'B {label}: close SAM 2 centre column {reply.x:.0f} (prompt {prompt[0]:.0f}, '
                               f'width {reply.z:.0f} px) moved the target {shift * 100:.1f} cm sideways')
        return shift

    def near_b_camera(self, t, label, center):
        """Range the selected object again from its SAM 2 mask at a close stationary stop.

        The vision node segments the next frame at the projected target, with no
        operator click. At about 0.24 m the 6.0-6.5 cm body spans about 165 px,
        so the range is known to about +-4 % (+-1 cm) instead of +-7 % at 0.66 m.
        Closer than that the body overfills the frame; the last close range is
        then kept, carried by a short odometry drive.
        Returns (target, interval, ray, lens distance) or None for the carried range.
        """
        station = self.cfg['stations']['B']
        target = self.b_target
        diameter = station['sam_diameter_range'][target]
        obj = point(t, center)
        reach = float(math.hypot(obj[0] - CAMERA_X, obj[1]))
        if self.info.k[0] * diameter[1] / reach > .75 * self.info.width:
            carried = getattr(self, 'b_near_pose', None)
            if carried is None:
                raise RuntimeError(f'B {label}: object too close for a SAM 2 range and no stand-off range')
            travel = float(np.linalg.norm(np.linalg.inv(t)[:2, 3] - carried[:2, 3]))
            if travel > .22:
                raise RuntimeError(f'B {label}: last close range is {travel:.3f} m of odometry behind')
            self.get_logger().info(f'B {label}: object too close to range; keeping the stand-off SAM 2 range '
                                   f'carried {travel * 100:.1f} cm by odometry')
            return None
        # The close view holds the whole body only within about +-2.9 cm of the lens
        # axis, and the docking heading follows the wall, not the object. Point the
        # lens at the target first and turn back afterwards, as near_b_marker does.
        # If the body is still cut by the frame edge (12-06 real B: 53-74 px off the
        # projected target), turn toward its visible columns and segment again.
        cam_yaw = float(self.cfg.get('camera_yaw') or 0.)
        reach_xy = math.hypot(obj[0], obj[1])

        def clear_to_turn(total):
            face_x = obj[0] - float(station.get('support_front') or 0.)
            if abs(total) > .35 or face_x - math.hypot(self.cfg['front_x'], .155) < .03:
                raise RuntimeError(f'B {label}: target {total:+.3f} rad off the lens axis and no room to turn')
            pts = self.laser()
            body = ((pts[:, 0] > self.cfg['rear_x']) & (pts[:, 0] < self.cfg['front_x'])
                    & (abs(pts[:, 1]) < .155))
            swept = np.where(pts[:, 0] > 0, math.hypot(self.cfg['front_x'], .155),
                             math.hypot(self.cfg['rear_x'], .155)) + .02
            blocked = (np.hypot(pts[:, 0], pts[:, 1]) < swept) & ~body
            # A clear bottle also returns ghost points short of its body along the beams
            # that hit it (12-06: 0.15-0.20 m ahead with the body at 0.29 m). Above the
            # low box nothing else stands between the nose and the target, and for
            # turns up to 0.35 rad the front edge only reaches such points within
            # about 1 cm of the nose.
            cone = math.atan2(station.get('center_to_front', {}).get(target, .03) + .03, reach_xy)
            off = np.arctan2(pts[:, 1], pts[:, 0]) - math.atan2(obj[1], obj[0])
            ghost = ((np.abs(np.arctan2(np.sin(off), np.cos(off))) < cone)
                     & (np.hypot(pts[:, 0], pts[:, 1]) < reach_xy) & (pts[:, 0] > self.cfg['front_x'] + .02))
            if np.any(blocked & ghost):
                self.get_logger().info(f'B {label}: ignoring {int(np.sum(blocked & ghost))} LiDAR returns '
                                       'short of the selected object inside its bearing cone')
            blocked &= ~ghost
            if not self.cfg.get('simulation', True):
                # 12-06 20:53 real: an isolated return beside the clear bottle (0.129, 0.068) stopped the turn.
                for i in np.where(blocked)[0]:
                    if np.count_nonzero(np.hypot(*(pts - pts[i]).T) < .03) <= 3:
                        blocked[i] = False
                        self.get_logger().info(f'B {label}: ignoring isolated LiDAR return {np.round(pts[i], 3)} m '
                                               'inside the turning circle')
            if np.any(blocked):
                raise RuntimeError(f'B {label}: LiDAR return {np.round(pts[blocked][0], 3)} m inside the '
                                   'turning circle; not turning to the target')

        turn = 0.
        for _ in range(4):
            turn = math.atan2(obj[1] - CAMERA_X * math.sin(turn), obj[0] - CAMERA_X * math.cos(turn)) - cam_yaw
        turned = 0.
        if abs(turn) > .03:
            clear_to_turn(turn)
            self.get_logger().info(f'B {label}: turning {turn:+.3f} rad to centre the close SAM 2 view')
            turned = turn - self.turn_by(turn, .015)
        try:
            # Prompt on the body just above the support, below the cut-off top of the close view.
            lift = station.get('surface_height')
            prompt = self.project_odom([*center[:2], lift + .030 if lift else center[2]])
            if (prompt is None or not 8 <= prompt[0] < self.info.width - 8
                    or not 8 <= prompt[1] < self.info.height - 8):
                raise RuntimeError(f'B {label}: selected object outside the close camera view (pixel {prompt})')
            # 12-06 19:51/20:02 real: with the bottle on the other side of the box the projected
            # prompt fell 4-5 cm aside, on the wall between bottle and cup (83-103 px masks).
            # A full mask whose range disagrees with the far interval is not the selected body:
            # prompt again 0.6 body widths to each side before giving up.
            first, cuts = np.array(prompt, dtype=float), 0
            sides = [-1., 1.] if self.b_width_bounds and not self.cfg.get('simulation', True) else []
            # 12-06 21:05 real (bottle left of the cup): the first automatic close mask merged the
            # bottle with the wall beside it (228 px), the next prompt fell on the wall and the gripper
            # closed between bottle and cup. The rules allow SAM 2 clicks: ask the operator once per
            # attempt at the first close stop; later checks prompt automatically on that target.
            click = (station.get('close_click') and not self.cfg.get('simulation', True)
                     and not getattr(self, 'b_close_clicked', False))
            for attempt in range(3 + len(sides)):
                clicking = click and attempt == 0
                self.pixel = None
                self.request_stamp = self.get_clock().now().nanoseconds
                if clicking:
                    self.get_logger().info(f'B {label}: click the {target} in the close SAM 2 window')
                if clicking:
                    self.vision_request(True, target, self.b_mode, None, close=True)
                else:
                    self.vision_request(True, target, self.b_mode, prompt)
                try:
                    self.wait(lambda: self.pixel is not None, 60 if clicking else 10,
                              'operator close SAM 2 click' if clicking else 'automatic close SAM 2 range')
                finally:
                    self.vision_request(False)
                reply = self.pixel.point
                self.get_logger().info(f'B {label}: close prompt column {prompt[0]:.0f} -> mask '
                                       + (f'columns {reply.x:.0f}-{reply.y:.0f} (cut)' if -1.5 < reply.z < 0 else
                                          f'centre {reply.x:.0f}, width {reply.z:.0f} px' if reply.z >= 0 else 'none'))
                if reply.z < -2.5 and target in station.get('close_centre_targets', ()):
                    # z = -3: the cup rim is cut by the top of the close frame; no range from it.
                    self.get_logger().info(f'B {label}: close {target} mask gives its centre column '
                                           f'{reply.x:.0f} only; keeping the LiDAR target')
                    return None
                if reply.z < -1.5:
                    raise RuntimeError(f'B {label}: no single payload mask above the box edge in the close view '
                                       '(prompt on the background; see the vision log)')
                if self.pixel.point.z >= 0:
                    if clicking:
                        self.b_close_clicked = True
                        break
                    if not sides:
                        break
                    along = self.close_mask_along(diameter)
                    if self.close_range_ok(along, self.b_width_bounds):
                        break
                    side = sides.pop(0)
                    expected = self.info.k[0] * float(np.mean(diameter)) / max(reach, .05)
                    column = float(np.clip(first[0] + side * .6 * expected, 8, self.info.width - 9))
                    self.get_logger().warn(f'B {label}: close mask range {along:.3f} m is outside the far interval '
                                           f'{np.round(self.b_width_bounds, 3).tolist()} m (not the selected body); '
                                           f'prompting again at column {column:.0f}')
                    prompt = np.array([column, first[1]])
                    continue
                # z = -1: the mask touched the frame edge; x and y are its first and last columns.
                left, right = self.pixel.point.x, self.pixel.point.y
                if clicking:
                    self.b_close_clicked = True  # the operator chose the body; turn to it, then prompt automatically
                if cuts >= 2:
                    raise RuntimeError(f'B {label}: close body still cut by the frame edge ({left:.0f}-{right:.0f} px)')
                expected = self.info.k[0] * float(np.mean(diameter)) / max(reach, .05)
                if left <= 1 and right >= self.info.width - 2:
                    raise RuntimeError(f'B {label}: close body wider than the frame')
                centre = right - expected / 2 if left <= 1 else left + expected / 2
                step = math.atan2(self.info.k[2] - centre, self.info.k[0])
                clear_to_turn(turned + step)
                self.get_logger().info(f'B {label}: body cut by the frame edge (columns {left:.0f}-{right:.0f}); '
                                       f'turning {step:+.3f} rad toward it')
                turned += step - self.turn_by(step, .015)
                cuts += 1
                prompt = np.array([self.info.k[2], prompt[1]])
                first = prompt.astype(float)
            # Read the image-time lens pose before turning back.
            stamp = self.pixel.header.stamp
            camera = self.wait(lambda: self.lookup('odom', 'camera_rgb_frame', stamp=stamp), 3,
                               'close image-time camera TF')
            self.mark_yaw()  # the new target is fixed in odom at this (stationary) pose
        finally:
            if turned:
                self.turn_by(-turned, .015)
        uv, width = (self.pixel.point.x, self.pixel.point.y), self.pixel.point.z
        yaw, pitch = float(self.cfg.get('camera_yaw') or 0.), float(self.cfg.get('camera_pitch') or 0.)
        bounds = silhouette_range(uv, width, diameter, self.info, camera, yaw, pitch)
        ray = pixel_ray(uv, self.info, camera, yaw, pitch)
        moved = ray[0] + ray[1] * (np.mean(bounds) / np.linalg.norm(ray[1][:2]))
        moved[2] = center[2]
        return moved, bounds, ray, reach

    def back_step(self, along, yaw, *, require_rear_scan=False):
        pts = self.laser()
        half_width = .17 if require_rear_scan else .14
        rear = pts[(pts[:, 0] < 0) & (abs(pts[:, 1]) < half_width), 0]
        if require_rear_scan and not len(rear):
            raise RuntimeError('no rear LiDAR coverage for B realignment')
        if len(rear) and self.cfg['rear_x'] - max(rear) < .09:
            raise RuntimeError('rear clearance insufficient while backing off the B shelf')
        gain, cap = heading_gains(self.cfg)
        self.drive(-min(.03, max(.012, -.75 * along)), np.clip(min(gain, 1.6) * yaw, -min(cap, .30), min(cap, .30)))

    def park(self, center, normal, room, target):
        # Cache the stationary target in odom, so losing the marker below the
        # camera's near field does not turn a stale base-relative pose into motion.
        station = self.cfg['stations'][room]
        real_b = room == 'B' and self.cfg.get('simulation') is False
        radius = station.get('center_to_front', {}).get(target, 0.) if room == 'B' else 0.
        nose = self.cfg['front_x']
        desired = station.get('front_gap_by_target', {}).get(target, station.get('front_gap', self.cfg['front_gap']))
        distance = nose + desired + radius
        # For a marker near the edge, converge laterally while there is still
        # room to turn. A shallow diagonal all the way to the face trips the
        # front clearance guard before the gripper is perpendicular.
        lookahead = .065 if ('classroom' in self.cfg or station.get('use_shelf_normal')) else .105
        # Raw LiDAR return that halts the base, and the accepted front gap.
        # The minimum of noisy beams reads short, so the base halts before this value.
        stop = self.cfg.get('front_stop', .080)
        face_stop = station.get('face_stop', stop)  # B box face below the LiDAR, from its marker
        low, high = station.get('front_gap_window_by_target', {}).get(
            target, self.cfg.get('front_gap_window', (.07, .100)))
        # B stops short first (far-range error up to about ±6 cm), remeasures
        # the face, docks, and measures it again before the arm moves.
        refine = room == 'B' and self.b_ray is not None
        near_standoff = float(station.get('near_standoff', .10))
        standoff = near_standoff if refine else 0.
        checks, retries, backing = 0, 0, False
        realign_until = None
        deadline = time.monotonic() + (90 if refine else 45)
        # A clear B target returns LiDAR ghosts short of its edge (12-06 bench, the bottle).
        clear = real_b and getattr(self, 'b_camera_depth', False) and target in station.get('clear_targets', ())
        lidar = None
        if clear:
            lidar = self.wait(lambda: self.lookup(BASE, self.scan.header.frame_id) if self.scan is not None else None,
                              2, 'LiDAR TF')[:2, 3]

        def ahead(pts, t, log=False):
            front = (pts[:, 0] > 0) & (abs(pts[:, 1]) < .13)
            if not self.cfg.get('simulation', True):
                # 12-06 20:34/20:36 real cup: one beam beside the clear bottle read 0.12-0.14 m (base x
                # 0.09-0.11) with the cup at 0.47 m, even in the 9-sweep median, and blocked the approach. A real
                # obstacle this close spans several 1-degree beams; drop returns with no neighbour
                # within 2.5 cm.
                # 12-06 21:27 real: two adjacent ghost returns 1.3 cm apart passed that test; a real
                # obstacle this close spans ten or more beams, so clusters of up to 3 returns are dropped.
                # 12-06 22:41/23:02 real cup (bottle on its right): a 4-5 return cluster at base x 0.105-0.135,
                # y -0.11..-0.13, about 12 cm in front of the clear bottle in free space, confirmed by the
                # stationary sweeps, stopped both approaches. A solid object at least 2 cm wide at 0.18 m
                # spans six or more 1-degree beams; drop clusters of up to front_ghost_points returns.
                sparse = int(station.get('front_ghost_points', 3))
                near = np.where(front & (pts[:, 0] - nose < stop + .05))[0]
                lone = np.zeros(len(pts), bool)
                for i in near:
                    lone[i] = np.count_nonzero(np.hypot(*(pts - pts[i]).T) < .03) <= sparse
                if log and np.any(lone):
                    self.get_logger().info(f'B front check ignores {np.count_nonzero(lone)} isolated LiDAR returns '
                                           f'(x {np.round(pts[lone, 0], 3).tolist()} m)')
                front &= ~lone
            if clear:
                ghost = front & edge_ghosts(pts, point(t, center), radius, origin=lidar)
                if log and np.any(ghost & (pts[:, 0] - nose < stop)):
                    self.get_logger().info(f'B front check ignores {np.count_nonzero(ghost)} LiDAR returns '
                                           f'short of the clear {target} edge (nearest x '
                                           f'{pts[ghost, 0].min():.3f} m)')
                front &= ~ghost
            return pts[front, 0]

        try:
            while time.monotonic() < deadline and rclpy.ok():
                self.spin()
                t = self.lookup(BASE, 'odom', fresh=0.5)
                if t is None and self.cfg.get('simulation') is False:
                    # Odometry arrives at about 2 Hz on the Pi 3, so one late message already exceeds 0.5 s.
                    self.drive()
                    self.get_logger().warn(f'{room} docking stopped while waiting for fresh odometry')
                    t = self.fresh_tf(BASE, 'odom', f'fresh {room} docking odometry', 1.25)
                if t is None:
                    raise RuntimeError('lost odometry while docking')
                if room != 'B':
                    obs = self.lookup_marker('odom', room, fresh=.18)
                    if obs is not None and np.linalg.norm(obs[:3, 3] - center) < .045:
                        center[:] = .75 * center + .25 * obs[:3, 3]
                        observed_normal = marker_normal(obs)
                        if not station.get('use_shelf_normal') and normal @ observed_normal > .975:
                            normal[:] = .8 * normal + .2 * observed_normal
                            normal[:] /= np.linalg.norm(normal)
                dock = center.copy()
                dock[:2] -= normal * (distance + standoff)
                dx, dy = point(t, dock)[:2]
                heading = t[:2, :2] @ normal
                left = np.array([-heading[1], heading[0]])
                along, across = np.dot([dx, dy], heading), np.dot([dx, dy], left)
                yaw = math.atan2(heading[1], heading[0])
                if realign_until is not None:
                    # A sideways close-range correction needs forward travel to converge.
                    # Reverse straight into observed space, then approach the same stand-off.
                    if along < .14:
                        if time.monotonic() >= realign_until or abs(yaw) > .15:
                            raise RuntimeError('could not back straight for B realignment')
                        self.back_step(along - .14, 0., require_rear_scan=True)
                        self.pause(.06)
                        continue
                    self.settle()
                    realign_until, backing = None, False
                    continue
                if real_b and self.b_view_marker is not None:
                    # The low box can sit entirely below the laser. Its printed
                    # face and measured offset bound travel independently of it.
                    face, inward = (getattr(self, 'b_near_face', None) or self.b_view_marker)[:2]
                    face_xy = point(t, face)[:2]
                    face_normal = t[:2, :2] @ inward
                    # Distance from the nearer front corner to the box plane.
                    clearance = (face_xy - [nose, 0.]) @ face_normal - .155 * abs(face_normal[1])
                    if clearance <= face_stop and not (backing and along < -.006):
                        obj = point(t, center)
                        gap = obj[0] - nose - radius
                        if low <= gap <= high and abs(obj[1]) < .040 and abs(yaw) < .24:
                            self.get_logger().info(f'B stopped at box face limit, selected target gap={gap:.3f} m')
                            break
                        raise RuntimeError(f'B box face clearance {clearance:.3f} m reached {face_stop:.3f} m')
                if backing and along < -.006:
                    self.back_step(along, yaw)
                elif along < .006:
                    # A B remeasure can move the target sideways by a centimetre or two;
                    # the arm's base joint takes up that offset at the shelf, and the
                    # last approach takes it up from the stand-off pose.
                    limit = .060 if standoff else (.040 if refine and checks else
                                                   float(self.cfg['stations'][room].get('dock_across_limit', .025)))
                    if abs(across) > limit or along < -.018:
                        raise RuntimeError(f'docking pose missed: along={along:.3f}, across={across:.3f}')
                    if abs(yaw) < 0.045:
                        if refine and checks < 7:
                            checks += 1
                            pts = self.stopped_scan(9)
                            t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.5), 2, 'stationary base')
                            label = 'stand-off' if standoff else 'docked'
                            shift = self.refine_b(center, normal, pts, t, .08 if standoff else .045, label)
                            if standoff:
                                # A large correction moves the stand-off pose itself. Go there
                                # (backing up if needed) and measure again, so the last approach
                                # starts square to the face with its whole length ahead.
                                if shift is not None and shift > .02 and retries < 3:
                                    retries += 1
                                    backing = True
                                    if real_b and getattr(self, 'b_camera_depth', False):
                                        lateral = float(point(t, center)[:2] @ left)
                                        if abs(lateral) > .060:
                                            realign_until = time.monotonic() + 10.
                                            self.get_logger().info(f'B close range shifted the dock line sideways '
                                                                   f'{lateral:+.3f} m; backing for realignment')
                                else:
                                    standoff = 0.
                                continue
                            gap = point(t, center)[0] - nose - radius
                            backing = shift is not None and gap < low
                            if shift is not None and not low <= gap <= high:
                                if checks >= 7:
                                    raise RuntimeError(f'B gap {gap:.3f} m outside {low:.3f}-{high:.3f} m after remeasuring')
                                continue
                        where = point(t, center)
                        self.get_logger().info(f'docked: target in base={where.round(4)}, '
                                               f'front gap={where[0] - nose - radius:.3f} m')
                        break
                    gain, cap = heading_gains(self.cfg)
                    turn = np.clip(min(gain, 1.6) * yaw, -min(cap, .40), min(cap, .40))
                    if not self.cfg.get('simulation', True) and abs(turn) < .05:
                        turn = math.copysign(.05, yaw)  # below this the real base does not start turning
                    self.drive(0., turn)
                else:
                    # Converge onto the normal before reaching the face. The
                    # heading stays well defined in the last few millimetres.
                    aim = lookahead * heading + across * left
                    if along < .11 and abs(across) < .014:
                        aim = heading  # within reach; face the shelf before closing the gap
                    bearing = math.atan2(aim[1], aim[0])
                    pts = self.laser()
                    front = ahead(pts, t)
                    speed = min(.11, max(.015, .75 * along)) if abs(bearing) < .42 else 0.
                    if along < .11 and abs(across) < .014 and abs(yaw) > .09:
                        speed = 0.
                    if speed and len(front) and min(front) - self.cfg['front_x'] < stop:
                        pts = self.stopped_scan(9 if room == 'B' else 5)
                        # The robot can coast while the stationary scans arrive.
                        # Express the new returns and the visual target in the same base pose.
                        t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.5), 2, 'stationary base')
                        front = ahead(pts, t, log=True)
                        if not len(front):
                            raise RuntimeError('lost front scan during clearance check')
                        blocked = min(front) - self.cfg['front_x'] < stop
                        heading = t[:2, :2] @ normal
                        yaw = math.atan2(heading[1], heading[0])
                        obj = point(t, center)
                        gap = obj[0] - nose - radius
                        if room != 'B' and low <= gap <= high and abs(obj[1]) < .025 and abs(yaw) < .15:
                            self.get_logger().info(f'{room} stopped at verified marker gap={gap:.3f} m')
                            break
                        depth = station.get('shelf_to_marker')
                        if room == 'B' and refine:
                            if self.refine_b(center, normal, pts, t, .08 if standoff else .055, 'LiDAR-stop') is not None:
                                standoff = 0.
                                heading = t[:2, :2] @ normal
                                yaw = math.atan2(heading[1], heading[0])
                                obj = point(t, center)
                                gap = obj[0] - nose - radius
                                # Allow several millimetres for the remaining ray/scan
                                # error if the stationary front beams permit it.
                                limit = high - .004 if not blocked else high
                                # The remeasured face can move the dock line sideways late in the
                                # approach; the arm's base joint reaches a target up to 4 cm aside.
                                if low <= gap <= limit and abs(obj[1]) < .040 and abs(yaw) < .24:
                                    self.get_logger().info(f'B stopped at LiDAR limit, target gap={gap:.3f} m, '
                                                           f'aside {obj[1]:+.3f} m, yaw {yaw:+.3f} rad')
                                    break
                                self.get_logger().info(f'B LiDAR stop not accepted: gap={gap:.3f} m, '
                                                       f'aside {obj[1]:+.3f} m, yaw {yaw:+.3f} rad, blocked={blocked}')
                                clearance = float(min(front)) - nose
                                creep = gap - (low + high) / 2
                                if (blocked and not self.cfg.get('simulation', True) and high < gap <= high + .025
                                        and abs(obj[1]) < .040 and abs(yaw) < .24 and clearance - creep > .02):
                                    # 12-06 21:29 real cup: stopped at gap 0.102 m (window to 0.098) by a five-beam
                                    # ghost cluster beside the clear bottle 4.5 cm ahead. Creep the last centimetres
                                    # by odometry while that return stays more than 2 cm away.
                                    self.get_logger().info(f'B final creep {creep * 100:.1f} cm by odometry; nearest '
                                                           f'stationary front return {clearance:.3f} m ahead')
                                    start = self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 2, 'creep odometry')
                                    until = time.monotonic() + 6.
                                    while time.monotonic() < until:
                                        now = self.lookup('odom', BASE, fresh=.5)
                                        if now is not None and np.linalg.norm(now[:2, 3] - start[:2, 3]) >= creep - .003:
                                            break
                                        self.drive(.025, 0.)
                                        self.pause(.06)
                                    self.drive()
                                    self.settle()
                                    t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.5), 2, 'stationary base')
                                    obj = point(t, center)
                                    gap = obj[0] - nose - radius
                                    self.get_logger().info(f'B stopped after creeping, target gap={gap:.3f} m, '
                                                           f'aside {obj[1]:+.3f} m')
                                    break
                                if gap < low:
                                    backing = True
                                    self.pause(.06)
                                    continue
                                if (abs(obj[1]) >= .040 or abs(yaw) >= .24) and retries < 3:
                                    # Back off and approach again square to the remeasured face.
                                    retries += 1
                                    standoff, backing = near_standoff, True
                                    self.pause(.06)
                                    continue
                        elif depth is not None and abs(obj[1]) < .025 and abs(yaw) < .24:
                            expected_face = obj[0] - depth / heading[0]
                            near = pts[(abs(pts[:, 1] - obj[1]) < .065) &
                                       (abs(pts[:, 0] - expected_face) < .055)]
                            if len(near) < 5:
                                raise RuntimeError(f'near shelf has only {len(near)} supporting LiDAR beams')
                            xs = near[:, 0]
                            at = float(np.median(xs)) + depth / max(.7, heading[0])
                            gap = at - nose - radius
                            self.get_logger().info(f'near shelf: beams={len(near)}, spread={np.ptp(xs):.3f}, '
                                                   f'object gap={gap:.3f}, yaw={yaw:.3f}')
                            spread = np.percentile(xs, 90) - np.percentile(xs, 10)
                            if (spread < .035 and min(near[:, 1]) < obj[1] < max(near[:, 1])
                                    and low <= gap <= high and abs(at - obj[0]) < .045):
                                obj[0] = at
                                center[:] = point(np.linalg.inv(t), obj)
                                self.get_logger().info(f'{room} stopped at LiDAR limit, target gap={gap:.3f} m')
                                break
                        if blocked:
                            raise RuntimeError(f'confirmed front clearance below {stop * 100:.1f} cm '
                                               f'(target in base {obj.round(3)})')
                        # The stationary sweeps cleared the isolated short return.
                        # Creep for a single control interval before rechecking.
                        speed = min(speed, .022)
                    gain, cap = heading_gains(self.cfg)
                    self.drive(speed, np.clip(gain * bearing, -cap, cap))
                self.pause(.06)
            else:
                raise RuntimeError('docking timeout')
        finally:
            self.drive()

        self.pause(.35)
        if real_b:
            pts = self.stopped_scan(9)
        t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.2), 2, 'base pose after braking')
        if real_b:
            shift = self.refine_b(center, normal, pts, t, .045, 'after braking')
            if shift is None:
                raise RuntimeError('B target distance unverified in the stopped scan; pick cancelled')
            if self.b_marker_axis is not None or getattr(self, 'b_near_pose', None) is not None:
                t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.2), 2, 'bench base after stopped observation')
        x, y = point(t, center)[:2]
        forward = x - nose - radius
        planar = math.hypot(x - nose, y) - radius
        if real_b and self.b_width_bounds and not getattr(self, 'b_arc_hit', False) and (
                self.b_marker_axis is not None or getattr(self, 'b_near_pose', None) is not None):
            # (Skipped once the target's own LiDAR arc placed it: it may lie beside the far ray.)
            # A low box or clear bottle may give no laser return. In bench
            # marker mode keep the entire silhouette uncertainty inside 10 cm.
            origin, ray = self.b_ray
            rim = [point(t, origin + ray * (d / np.linalg.norm(ray[:2])))[:2] - [nose, 0.]
                   for d in self.b_width_bounds]
            near_radius = min(radius, .5 * station['sam_diameter_range'][target][0])
            worst = max(np.linalg.norm(p) for p in rim) - near_radius
            if worst > .10:
                raise RuntimeError(f'B physical diameter interval allows a {worst:.3f} m gap after braking')
        self.get_logger().info(f'{room} after braking: estimated front-centre distance={planar:.4f} m, '
                               f'forward gap={forward:.4f} m, lateral={y:+.4f} m')
        if not (low <= forward <= high and planar <= .10):
            raise RuntimeError(f'{room} outside approach limits after braking: forward {forward:.4f} m '
                               f'(allowed {low:.3f}–{high:.3f}), planar {planar:.4f} m (maximum 0.100)')

    def prepare_b_lift_view(self, center, target):
        witness = self.cfg.get('lift_camera')
        if witness:
            topic, frame = witness['camera_info'], witness['rgb_frame']
            yaw, pitch = witness.get('yaw', 0.), witness.get('pitch', 0.)
            infos = deque(maxlen=1)
            sub = self.create_subscription(CameraInfo, topic, infos.append, qos_profile_sensor_data)
            try:
                info = self.wait(lambda: infos[-1] if infos and self.fresh(infos[-1].header.stamp, .5)
                                 else None, 3., 'calibrated B lift camera info')
            finally:
                self.destroy_subscription(sub)
        else:
            topic, frame = self.cfg['camera_info'], 'camera_rgb_frame'
            yaw, pitch = self.cfg.get('camera_yaw') or 0., self.cfg['camera_pitch']
            info = self.info
        if (info is None or info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial')
                or len(info.k) != 9 or len(info.d) not in (0, 4, 5, 8, 12, 14)
                or not np.isfinite([*info.k, *info.d]).all()
                or min(info.k[0], info.k[4], info.width, info.height) <= 0):
            raise ValueError('B lift camera requires calibrated intrinsics')
        camera = self.wait(lambda: self.lookup('odom', frame), 3., 'stationary B lift camera transform')
        base = self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 3., 'stationary B lift base transform')
        b = self.cfg['stations']['B']
        radius = lower_body_radius(b, target)
        def patches(delta):
            return body_patch_pixels(center, b['surface_height'], radius,
                                     camera, info, yaw, pitch, base[:3, :3] @ delta)
        for rise in (.012, .040):
            uv, dest, half = patches([0., 0., rise])
            check_patch_bounds((info.height, info.width), uv, dest, half, f'+{rise*1000:.0f} mm')
            if min(uv[:, 1]-dest[:, 1]) < 7. or info.height-round(max(uv[:, 1]))-3*half < 16:
                raise RuntimeError(f'B lift unverified: insufficient projected rise or support view at +{rise*1000:.0f} mm')
        image_topic = topic.rsplit('/', 1)[0] + '/image_raw/compressed'
        shape = (info.height, info.width)
        frames = deque(maxlen=1)
        sub = self.create_subscription(CompressedImage, image_topic, frames.append, qos_profile_sensor_data)
        try:
            frame = self.wait(lambda: frames[-1] if frames and self.fresh(frames[-1].header.stamp, .4)
                              else None, 3., 'B target before the hand enters the view')
            before = decode_lift_image(frame.data, shape)
            check_visible_patches(before, uv, dest, half)
        finally:
            self.destroy_subscription(sub)
        return image_topic, shape, patches, before

    def verified_b_lift(self, goal, target, view):
        """Measure the real hand and the selected object before allowing transport."""
        joints, images = deque(maxlen=1), deque(maxlen=1)
        # view is None in b_lift_evidence 'gripper' mode: jaw and arm readback only.
        topic, image_shape, patches, before = view if view is not None else (None,)*4
        reference = last_stamp = fault = None
        empty = self.cfg['gripper_empty_closed'][target]
        width_change = max(.0007, 2*(empty['max']-empty['min']))
        # Real kit, user 12-06 17:35: a PET bottle may crush while lifted; carry on while the jaw
        # stays above the empty-hand limit and does not open.
        squeeze = (not self.cfg.get('simulation', True)
                   and bool((self.cfg['stations']['B'].get('lift_sag_tolerance') or {}).get('allow_squeeze')))
        # Real kit: ros2_control near 4 Hz with jitter (12-06 16:52 failed at the 0.6 s limit).
        age = float(self.cfg.get('joint_feedback_age', .6)) * 1e9

        def record_joints(msg):
            nonlocal last_stamp, fault
            joints.append(msg)
            if reference is None or fault is not None:
                return
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if last_stamp is not None and stamp <= last_stamp:
                return
            jaw = dict(zip(msg.name, msg.position)).get('gripper_left_joint', math.nan)
            if last_stamp is not None and stamp-last_stamp > age:
                fault = 'B grip unverified: gap in joint feedback while holding the payload'
            elif (not self.b_empty_limit < jaw < self.open_joint-.00015
                  or (jaw-reference if squeeze else abs(jaw-reference)) > width_change):
                fault = f'B grip unverified: retained jaw position changed from {reference:.5f} to {jaw:.5f} m'
            last_stamp = stamp

        joint_sub = self.create_subscription(JointState, '/joint_states', record_joints, qos_profile_sensor_data)
        image_sub = (self.create_subscription(CompressedImage, topic, images.append, qos_profile_sensor_data)
                     if view is not None else None)
        b = self.cfg['stations']['B']
        consumed = {}

        def check_hold():
            if fault is not None:
                raise RuntimeError(fault)
            if last_stamp is None or not -.2e9 <= self.get_clock().now().nanoseconds-last_stamp <= age:
                raise RuntimeError('B grip unverified: lost fresh jaw feedback during motion')

        def next_sample(messages, label):
            since = self.get_clock().now().nanoseconds
            def latest():
                if messages:
                    stamp = messages[-1].header.stamp
                    ns = Time.from_msg(stamp).nanoseconds
                    if ns >= since and ns > consumed.get(label, -1) and self.fresh(stamp, .4):
                        consumed[label] = ns
                        return messages[-1]
            return self.wait(latest, 3., label)

        def hand_sample():
            msg = next_sample(joints, 'a new real B arm/gripper reading')
            positions = dict(zip(msg.name, msg.position))
            try:
                q = [positions[f'joint{i}'] for i in range(1, 5)]
                jaw = positions['gripper_left_joint']
                wheels = np.array([positions[name] for name in ('wheel_left_joint', 'wheel_right_joint')])
            except KeyError as exc:
                raise RuntimeError(f'B lift unverified: missing measured joint {exc}') from exc
            if not np.isfinite([*q, *wheels, jaw]).all():
                raise RuntimeError('B lift unverified: invalid arm, jaw or wheel readings')
            return q, wheels, jaw

        def read_hand():
            # The hardware action may report success while the jaws are still
            # closing. Require four fresh readings spanning at least 0.30 s.
            q, initial_wheels, jaw = hand_sample()
            window = deque([np.array([*q, jaw])], maxlen=4)
            deadline = time.monotonic() + 3.
            while time.monotonic() < deadline:
                self.pause(.10)
                q, wheels, jaw = hand_sample()
                if np.max(abs(wheels-initial_wheels)) > .02:
                    raise RuntimeError('B lift unverified: wheels moved during a stationary hand reading')
                window.append(np.array([*q, jaw]))
                if len(window) == 4 and np.all(np.ptp(window, axis=0) <= [.008]*4 + [.0002]):
                    if reference is None and jaw >= self.open_joint-.00015:
                        continue
                    tip = check_hand(q, jaw, self.b_empty_limit, self.open_joint)
                    return q, tip, wheels, jaw
            raise RuntimeError('B lift unverified: arm or jaw did not settle in a closed grasp')

        def capture():
            msg = next_sample(images, 'a new real B lift image')
            return decode_lift_image(msg.data, image_shape)

        def witness(delta):
            if view is None:
                # No image of the object. A dropped payload lets the jaw close
                # towards the empty-hand range, which the joint monitor latches.
                for _ in range(2):
                    self.pause(.15)
                    check_hold()
                self.get_logger().info(f'B measured tool rise {delta[2]*1000:.1f} mm with the jaw held near '
                                       f'{reference:.5f} m (gripper readback only, no image check)')
                return
            uv, dest, half = patches(delta)
            for _ in range(2):
                after = capture()
                shift = check_object_rise(before, after, uv, dest, half)
                self.pause(.15)
                check_hold()
            self.get_logger().info(f'B measured tool rise {delta[2]*1000:.1f} mm and lower-object image motion '
                                   f'{shift.round(1)} px on two settled images')

        retain_joints = False
        try:
            _, start, wheels0, jaw = read_hand()
            if np.linalg.norm(start-goal) > .012:
                raise RuntimeError(f'B lift unverified: measured fingers at {start.round(4)}, goal {goal.round(4)}')
            reference = jaw
            last_stamp = Time.from_msg(joints[-1].header.stamp).nanoseconds
            if not self.cfg.get('simulation', True) and b.get('lift_regardless'):
                # User 12-06 22:57: "덜 잡혀도 무조건 잡아 올리게". A failed hold check during
                # motion is logged once and the payload is carried on.
                def lenient_hold():
                    try:
                        check_hold()
                    except RuntimeError as exc:
                        self.get_logger().warn(f'{exc}; carrying on anyway (lift_regardless)')
                        self.b_hold_check = None
                self.b_hold_check = lenient_hold
            else:
                self.b_hold_check = check_hold
            step = np.array([0., 0., .012])
            sag = None if self.cfg.get('simulation', True) else b.get('lift_sag_tolerance')
            if view is not None:
                closed = capture()
                uv, dest, half = patches(step)
                check_visible_patches(before, uv, dest, half)
                check_patches_after_closing(before, closed, uv, half)
                if goal[2] - b['surface_height'] < .028:
                    raise RuntimeError('B lift unverified: fingers may hide the lower-body patches')
            self.get_logger().info(f'B jaw {jaw:.5f} m above empty-close limit {self.b_empty_limit:.5f} m; '
                                   'checking a 12 mm tool and object lift')
            self.arm(start+step, 'short B lift')
            self.pause(.25)
            q, _, wheels, _ = read_hand()
            if np.max(abs(wheels-wheels0)) > .03:
                raise RuntimeError('B lift unverified: wheels moved during the observation')
            delta = check_rise(start, q, start+step, tolerance=sag)
            witness(delta)
            lift_goal = start + [0., 0., .040]
            self.arm(lift_goal, 'lift')
            self.pause(.25)
            q, _, wheels, _ = read_hand()
            delta = check_rise(start, q, lift_goal, tolerance=sag)
            if np.max(abs(wheels-wheels0)) > .03:
                raise RuntimeError('B lift unverified: wheels moved during the lift')
            witness(delta)
            if view is None:
                # Hold the payload clear of the support, then measure again: the arm
                # must not sag (16:49 bench) and the jaw must not have moved.
                for _ in range(5):
                    self.pause(.20)
                    check_hold()
                q, _, wheels, _ = read_hand()
                check_hold()
                if np.max(abs(wheels-wheels0)) > .03:
                    raise RuntimeError('B lift unverified: wheels moved during the hold')
                delta = check_rise(start, q, lift_goal, tolerance=sag)
                self.get_logger().info(f'B held {delta[2]*1000:.1f} mm above the grasp for 1 s with the jaw '
                                       f'unchanged (gripper readback only)')
            # Real kit: fold the loaded arm at once, also at the B table. joint2 dropped its
            # torque (overload) twice on 12-06 holding a full bottle at reach for 1-2 min.
            if not self.at_b or sag:
                carry = np.array([.110, 0., .305])
                self.arm(carry, 'carry above base')
                self.pause(.25)
                q, tip, wheels, _ = read_hand()
                check_hold()
                tip_limit, joint_limit = (.010, .045) if not sag else (sag.get('carry_tip', .035), sag['joint'])
                if (np.max(abs(wheels-wheels0)) > .03 or np.linalg.norm(tip-carry) > tip_limit
                        or np.max(abs(np.asarray(q)-horizontal_grasp_joints(carry))) > joint_limit):
                    raise RuntimeError('B carry unverified: measured arm did not reach its carry pose at rest')
                self.get_logger().info(f'B carry pose held: tip error {np.linalg.norm(tip-carry)*1000:.1f} mm, '
                                       f'jaw unchanged')
            if not self.at_b:
                self.b_hold_subscription = joint_sub
                retain_joints = True
        finally:
            if image_sub is not None:
                self.destroy_subscription(image_sub)
            if not retain_joints:
                self.b_hold_check = None
                self.destroy_subscription(joint_sub)

    def end_b_hold(self):
        self.b_hold_check = None
        if self.b_hold_subscription is not None:
            self.destroy_subscription(self.b_hold_subscription)
            self.b_hold_subscription = None

    def centre_on_a_foot(self, goal, approach, station, label='docked'):
        """Real A grasp target from the pedestal foot in a stopped LiDAR sweep; (goal, measured).

        Rewritten 12-07 01:20 (see a_foot_offsets): unsteady beams are rejected first; the foot is
        the near-face band; sideways and depth come from it within limits. Without a usable foot
        the grasp goes scan_foot_to_grasp past the tag face, the depth of the 00:12 success
        (its foot face was 0.1 cm from the tag face); the tag face alone missed at 23:56 and 00:56.
        """
        forward = np.asarray(approach, float)[:2] / np.linalg.norm(approach[:2])
        side = np.array([-forward[1], forward[0]])
        to_grasp = float(station.get('scan_foot_to_grasp', .03))
        fallback = goal.copy()
        fallback[:2] += to_grasp * forward
        sweep = self.median_sweep(5)
        tf = self.lookup(BASE, sweep.header.frame_id)
        if tf is None:
            self.get_logger().warn(f'A foot {label}: no LiDAR TF; grasping {to_grasp * 100:.1f} cm past the tag face')
            return fallback, False
        raw = np.asarray(self.sweep_samples, float)
        lo, hi = sweep.range_min, sweep.range_max
        ok = (raw >= lo) & (raw <= hi)
        top = np.max(np.where(ok, raw, -np.inf), axis=0)
        bottom = np.min(np.where(ok, raw, np.inf), axis=0)
        spread = np.where(ok.sum(axis=0) >= 3, top - bottom, np.nan)
        ranges = np.asarray(sweep.ranges, float)
        angles = sweep.angle_min + np.arange(ranges.size) * sweep.angle_increment
        valid = np.isfinite(ranges) & (ranges >= lo) & (ranges <= hi)
        xy = (tf[:2, :2] @ np.array([ranges[valid] * np.cos(angles[valid]),
                                     ranges[valid] * np.sin(angles[valid])])).T + tf[:2, 3]
        rel = xy - goal[:2]
        sideways, deeper, info = a_foot_offsets(rel @ forward, rel @ side, spread[valid],
                                                float(station['scan_foot_width']), to_grasp,
                                                float(station.get('scan_noise_limit', .015)))
        if sideways is None:
            self.get_logger().warn(f'A foot {label}: {info}; grasping {to_grasp * 100:.1f} cm past the tag face '
                                   f'-> {fallback.round(4)}')
            return fallback, False
        low, high = station.get('scan_foot_deeper', (-.01, .07))
        if abs(sideways) > float(station.get('scan_foot_side_limit', .04)) or not low <= deeper <= high:
            self.get_logger().warn(f'A foot {label}: group {sideways * 100:+.1f} cm aside, {deeper * 100:+.1f} cm deeper '
                                   f'is outside the limits; grasping {to_grasp * 100:.1f} cm past the tag face')
            return fallback, False
        moved = goal.copy()
        moved[:2] += sideways * side + deeper * forward
        self.get_logger().info(
            f'A pedestal foot {label} from LiDAR ({info[0]} returns, {info[1] * 100:.1f} cm wide, beam spread '
            f'{info[2] * 100:.1f} cm): grasp {sideways * 100:+.1f} cm sideways, {deeper * 100:+.1f} cm deeper '
            f'than the tag -> {moved.round(4)}')
        return moved, True

    def square_to_a_foot(self, center, station):
        """Turn the docked base square to the A pedestal foot face seen by a stopped sweep; True if turned.

        12-09 13:11 real: A docked a few degrees askew (the 25 mm tag normal is noisy at close range)
        and the left finger nearly missed the foot. The foot face gives 20+ stopped returns across
        7-8 cm (beam spread 0.0-0.1 cm), a steadier direction than the small tag.
        """
        limits = station.get('square_to_foot', (.035, .15))
        if not limits:
            return False
        low, high = map(float, limits)
        t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.5), 2, 'stationary base')
        tag = point(t, center)[:2]
        sweep = self.median_sweep(5)
        tf = self.lookup(BASE, sweep.header.frame_id)
        if tf is None:
            self.get_logger().warn('A squaring skipped: no LiDAR TF')
            return False
        raw = np.asarray(self.sweep_samples, float)
        lo, hi = sweep.range_min, sweep.range_max
        ok = (raw >= lo) & (raw <= hi)
        spread = np.where(ok.sum(axis=0) >= 3, np.max(np.where(ok, raw, -np.inf), axis=0) -
                          np.min(np.where(ok, raw, np.inf), axis=0), np.nan)
        ranges = np.asarray(sweep.ranges, float)
        angles = sweep.angle_min + np.arange(ranges.size) * sweep.angle_increment
        valid = np.isfinite(ranges) & (ranges >= lo) & (ranges <= hi)
        xy = (tf[:2, :2] @ np.array([ranges[valid] * np.cos(angles[valid]),
                                     ranges[valid] * np.sin(angles[valid])])).T + tf[:2, 3]
        rel = xy - tag
        sideways, _, info = a_foot_offsets(rel[:, 0], rel[:, 1], spread[valid], float(station['scan_foot_width']),
                                           0., float(station.get('scan_noise_limit', .015)))
        if sideways is None:
            self.get_logger().warn(f'A squaring skipped: {info}')
            return False
        angle = -math.atan(info[3])  # base x onto the inward face normal
        if abs(angle) < low:
            self.get_logger().info(f'A base square to the foot face ({math.degrees(angle):+.1f} deg, {info[0]} returns)')
            return False
        if abs(angle) > high:
            self.get_logger().warn(f'A squaring skipped: foot face {math.degrees(angle):+.1f} deg off is beyond '
                                   f'{math.degrees(high):.0f} deg')
            return False
        residual = self.turn_by(angle, .012)
        self.get_logger().info(f'A squared to the foot face: turned {math.degrees(angle):+.1f} deg '
                               f'({info[0]} returns, residual {math.degrees(residual):+.1f} deg)')
        return True

    def a_insert_check(self, goal, tag_goal, approach, station, label):
        """Re-measure the A foot with the fingers spread in front of it; follow it if it moved."""
        new, measured = self.centre_on_a_foot(tag_goal, approach, station, label)
        if not measured:
            return goal
        forward = np.asarray(approach, float)[:2] / np.linalg.norm(approach[:2])
        side = np.array([-forward[1], forward[0]])
        delta = (new - goal)[:2]
        if abs(delta @ side) > .005 or abs(delta @ forward) > .008:
            self.get_logger().warn(f'A insert check {label}: moving the grasp {delta @ side * 100:+.1f} cm sideways, '
                                   f'{delta @ forward * 100:+.1f} cm deeper')
            return new
        self.get_logger().info(f'A insert check {label}: foot where expected ({delta @ side * 100:+.1f}, '
                               f'{delta @ forward * 100:+.1f} cm)')
        return goal

    def fresh_jaw(self, seconds=2.):
        """Gripper joint from a /joint_states message stamped after this call."""
        got = []
        sub = self.create_subscription(JointState, '/joint_states', got.append, qos_profile_sensor_data)
        since = self.get_clock().now().nanoseconds
        def latest():
            for msg in reversed(got):
                if 'gripper_left_joint' in msg.name and Time.from_msg(msg.header.stamp).nanoseconds >= since:
                    return float(msg.position[list(msg.name).index('gripper_left_joint')])
        try:
            return self.wait(latest, seconds, 'a fresh gripper reading')
        finally:
            self.destroy_subscription(sub)

    def steer_insert(self, waypoints, approach, label):
        """Stationary cup arc check during the insertion; shift the remaining waypoints sideways."""
        station = self.cfg['stations']['B']
        forward = np.asarray(approach[:2], float) / np.linalg.norm(approach[:2])
        side = np.array([-forward[1], forward[0]])
        pts = self.stopped_scan(5)
        found = scan_round_near(pts, np.zeros(3), np.r_[forward, 0.], np.r_[self.b_insert_cup, 0.],
                                self.b_scan_radius, half_width=.04, depth_window=.04,
                                background_gap=station.get('scan_background_gap', .075),
                                background_max=station.get('scan_background_max', .30))
        if found is None:
            self.get_logger().info(f'B insert {label}: cup arc not found near the fingers; keeping the line')
            return waypoints
        moved = float((found[0] - self.b_insert_cup) @ side)
        self.b_insert_cup = np.asarray(found[0], float)
        if abs(moved) < float(station.get('insert_steer_min', .004)):
            self.get_logger().info(f'B insert {label}: cup arc in place ({moved * 1000:+.1f} mm, {found[3]} returns)')
            return waypoints
        cap = float(station.get('insert_steer_cap', .025))
        wanted = moved + math.copysign(float(station.get('insert_steer_extra', .008)), moved)
        total = max(-cap, min(cap, self.b_insert_shift + wanted))
        shift, self.b_insert_shift = total - self.b_insert_shift, total
        self.get_logger().warn(f'B insert {label}: cup arc moved {moved * 1000:+.1f} mm sideways (a finger is pushing '
                               f'it); steering the gripper {shift * 1000:+.1f} mm (total {total * 1000:+.1f} mm)')
        return [np.asarray(w, float) + np.r_[shift * side, 0.] for w in waypoints]

    def manipulate(self, room, center, normal, target):
        if room == 'B':
            self.correct_yaw(center, normal, 'before the grasp')
        t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.5), 2, 'stationary base')
        station = self.cfg['stations'][room]
        xyz = center.copy()
        insert_back = 0.  # keep the target's entry/pre-grasp waypoints where they were before the deeper grasp
        if room == 'B':
            surface = station.get('surface_height')
            height = station.get('grasp_height_above_surface', {}).get(target)
            if not self.cfg['simulation'] and height is not None:
                xyz[2] = surface + height
            else:
                xyz[2] += station.get('grasp_z_offsets', {}).get(target, station.get('grasp_z_offset'))
            if surface is not None:
                # The OMX finger roots, 3.6-6.6 cm behind the end-effector point, reach
                # 2.9 cm below the finger axis (gripper_*_palm.stl). Keep them above a
                # support that extends that far in front of the object: a shelf face more
                # than 3.6 cm ahead, or one the LiDAR cannot see (a wall behind the object).
                ahead = station.get('support_front')
                if ahead is None:
                    ahead = station.get('shelf_to_object')
                floor = surface + station.get('palm_clearance', .034)
                if (ahead is None or not 0 <= ahead <= .036) and xyz[2] < floor:
                    self.get_logger().info(f'B grasp raised {(floor - xyz[2]) * 100:.1f} cm so the finger roots '
                                           f'clear the support top at {surface:.3f} m')
                    xyz[2] = floor
                self.grasp_above_shelf = xyz[2] - surface
            insert = station.get('grasp_insert', {}).get(target) if not self.cfg['simulation'] else None
            if insert:
                xyz[:2] += insert * normal[:2] / np.linalg.norm(normal[:2])
                self.get_logger().info(f'B grasp pushed {insert * 100:.1f} cm deeper than the perceived centre')
                # 12-06 23:06 real cup (os_run5 scans): with the entry 6.5 cm back from the deeper goal the
                # descending fingertips met the rim 3.5 cm in front of the centre and knocked the cup over
                # (22:51: pushed it 1.5 cm). 21:53, 6.5 cm in front of the centre, left it in place.
                if target in station.get('waypoints_from_centre', ()):
                    insert_back = insert
        else:
            depth, left, up = station['offset']
            if room == 'C' and self.grasp_above_shelf is not None and station.get('marker_to_surface') is not None:
                depth = station.get('place_depth_by_target', {}).get(target, depth)
                up = station['marker_to_surface'] + self.grasp_above_shelf
                up += station.get('release_clearance', {}).get(target, 0.)
            xyz[:2] += depth * normal + left * np.array([-normal[1], normal[0]])
            xyz[2] += up
        goal = point(t, xyz)
        self.get_logger().info(f'{room} perceived end_effector_link target {goal.round(4)} in {BASE}')
        a_foot = room == 'A' and not self.cfg['simulation'] and station.get('scan_foot_width')
        if a_foot and self.square_to_a_foot(center, station):
            t = self.wait(lambda: self.lookup(BASE, 'odom', fresh=.5), 2, 'stationary base')
            goal = point(t, xyz)
            self.get_logger().info(f'{room} target after squaring {goal.round(4)} in {BASE}')
        if a_foot:
            tag_goal = goal
            goal, _ = self.centre_on_a_foot(goal, t[:2, :2] @ normal[:2], station)
        # With fingers horizontal, move into the grasp from the front; lift
        # before folding so the payload clears the supporting surface.
        # A cup can flare wider than the opened fingers above the grasp point.
        # At such a place station keep the arm level until the fingers clear it.
        level_withdrawal = station.get('level_withdrawal', {}).get(target, 0.) if room == 'C' else 0.
        if not level_withdrawal:
            approach = t[:2, :2] @ normal
            pre = self.open_arm_waypoint(goal, approach, back_by(
                station.get('approach_waypoints', {}).get(target), insert_back))
        above = goal + [0., 0., .040]
        if room != 'C':
            if room == 'B' and not self.cfg['simulation']:
                # 'gripper' mode: the robot camera cannot see the lower body near the
                # docked table, so the lift is accepted on jaw and arm readback only.
                view = self.prepare_b_lift_view(center, target) if lift_evidence_mode(self.cfg) == 'image' else None
            self.grip(True)
            entry = back_by(station.get('entry_waypoints', {}).get(target), insert_back)
            if entry:
                self.arm(self.open_arm_waypoint(goal, approach, entry), 'open fingers clear of rim')
            steer = (room == 'B' and not self.cfg['simulation'] and getattr(self, 'b_scan_radius', None)
                     and target in station.get('insert_steer_targets', ()))
            if steer:
                # User 12-06 22:58: if the fingers seem to touch the cup, adjust the direction
                # slightly and still push the gripper deep. Re-fit the cup arc at rest before
                # each part of the insertion and follow a cup that a finger has pushed aside.
                self.b_insert_cup, self.b_insert_shift = point(t, center)[:2].copy(), 0.
                pre, goal = self.steer_insert([pre, goal], approach, 'before pre-grasp')
            self.arm(pre, 'pre-grasp')
            if steer:
                goal, = self.steer_insert([goal], approach, 'at pre-grasp')
                middle = (pre + goal) / 2.
                self.arm(middle, 'half-way into the grasp')
                goal, = self.steer_insert([goal], approach, 'half-way in')
            if a_foot:
                # User 12-07: with the fingers spread, use the LiDAR so the object ends up inside the gripper.
                goal = self.a_insert_check(goal, tag_goal, approach, station, 'at pre-grasp')
            self.arm(goal, 'perceived pick')
            pre_close = self.closed_joint + .004
            if pre_close < self.open_joint:
                self.move_jaw(pre_close, 'pre-close')
            self.grip(False)
            self.pause(9.5 if self.cfg['simulation'] else .35)
            if a_foot and station.get('empty_jaw') is not None:
                jaw = self.fresh_jaw()
                if jaw < float(station['empty_jaw']):
                    # 12-07 00:56: the jaw read -0.0020 (empty); 00:12 held the A object at +0.00104.
                    self.get_logger().warn(f'A grasp empty (jaw {jaw:.5f} m); opening and trying once more')
                    self.grip(True)
                    self.arm(pre, 'back to pre-grasp')
                    goal = self.a_insert_check(goal, tag_goal, approach, station, 'retry')
                    self.arm(goal, 'perceived pick (retry)')
                    if pre_close < self.open_joint:
                        self.move_jaw(pre_close, 'pre-close')
                    self.grip(False)
                    self.pause(.35)
                    jaw = self.fresh_jaw()
                    if jaw < float(station['empty_jaw']):
                        self.get_logger().warn(f'A grasp still empty after the retry (jaw {jaw:.5f} m); carrying on')
                    else:
                        self.get_logger().info(f'A retry holds the object (jaw {jaw:.5f} m)')
                else:
                    self.get_logger().info(f'A grasp holds the object (jaw {jaw:.5f} m)')
            if room == 'B' and not self.cfg['simulation'] and station.get('lift_regardless'):
                try:
                    self.verified_b_lift(goal, target, view)
                except RuntimeError as exc:
                    # User 12-06 22:57: lift it whatever the readback says.
                    self.get_logger().warn(f'B lift check failed ({exc}); lifting and carrying anyway '
                                           f'(lift_regardless)')
                    self.b_hold_check = None
                    self.arm(goal + [0., 0., .040], 'lift (unchecked)')
                    self.arm(np.array([.110, 0., .305]), 'carry above base (unchecked)')
            elif room == 'B' and not self.cfg['simulation']:
                self.verified_b_lift(goal, target, view)
            else:
                self.arm(goal + [0., 0., .040], 'lift')  # the A insert check may have moved the goal
                if not self.at_b or room == 'A':  # do not hold the A object on an extended arm
                    self.arm([.110, 0., .305], 'carry above base')
        else:
            self.arm(above, 'above place')
            self.arm(goal, 'perceived place')
            if self.b_hold_check is not None:
                self.b_hold_check()
                self.end_b_hold()
            self.grip(True)
            self.phase('RELEASED')
            self.pause(2.0)
            self.get_logger().info(f'Place + 2 s: ROS={(self.get_clock().now().nanoseconds-self.start_ros)/1e9:.2f}s '
                                   f'wall={time.monotonic()-self.start_wall:.2f}s from navigation start, '
                                   f'{time.monotonic()-self.command_time:.2f}s since start command accepted')
            if level_withdrawal:
                self.get_logger().info(f'{room} withdrawing open fingers horizontally by {level_withdrawal:.3f} m')
                self.retreat(level_withdrawal, speed=.03)
            else:
                self.arm(pre, 'withdraw from place')
            self.stow()

    def skip_station(self, station, exc):
        """Stop what the failed station left running and fold the arm, so the C leg can still score."""
        failed = self.state
        self.get_logger().error(f'{station} failed in {failed}: {exc}; skipping the {station} pick and '
                                'continuing to C (continue_after_a_failure)')
        self.stop()
        if self.stopping_goal:
            try:
                self.wait(lambda: not self.stopping_goal, 6., 'skipped-station action stop')
            except RuntimeError:
                # The failed station's goal must not hold the rest of the attempt.
                self.get_logger().warn('stop of the failed action unconfirmed; continuing to C')
                self.stopping_goal = False
                self.pending_goal = self.active_goal = None
        self.drive()
        self.phase(station + '_SKIPPED')
        # Leave the jaw as it is: if the object was already gripped, it is still carried to C.
        for attempt in (1, 2):
            began = time.monotonic()
            try:
                self.stow()
                return
            except (RuntimeError, ValueError) as err:
                self.get_logger().warn(f'folding the arm after the skipped {station} pick failed '
                                       f'({attempt}/2): {err}')
                self.stop()
                self.stopping_goal = False
                self.pending_goal = self.active_goal = None
                if time.monotonic() - began > 10.:  # a slow failure (e.g. arm torque off) will not improve
                    break
        self.get_logger().warn('arm not confirmed folded; driving to C anyway')

    def retreat(self, distance=.19, speed=.075, minimum=None):
        start = self.fresh_tf('odom', BASE, 'odometry')[:2, 3]
        deadline = time.monotonic() + 12
        try:
            while time.monotonic() < deadline:
                self.spin()
                t = self.lookup('odom', BASE, fresh=.5)
                if t is None:
                    t = self.fresh_tf('odom', BASE, 'odometry while leaving shelf', .5)
                if np.linalg.norm(t[:2, 3] - start) >= distance:
                    return
                pts = self.laser()
                rear = np.sort(pts[(pts[:, 0] < 0) & (abs(pts[:, 1]) < .14), 0])
                # 12-12 real: one stray beam ~5 cm behind the base failed a run right after a good A pick.
                # Need two beams to call the rear blocked.
                if len(rear) >= 2 and self.cfg['rear_x'] - rear[-2] < .09:
                    gone = float(np.linalg.norm(t[:2, 3] - start))
                    if minimum is not None and gone >= minimum:
                        self.get_logger().warn(f'retreat stopped after {gone:.2f} m of {distance:.2f} m: rear clearance')
                        return
                    raise RuntimeError('rear clearance insufficient')
                self.drive(-speed)
                self.pause(.08)
            raise RuntimeError('could not leave shelf')
        finally:
            self.drive()

    def gate(self, action):
        if action in self.command_steps:
            if action in self.early_commands:
                self.get_logger().info(f'{action} command already received; continuing without waiting')
                self.command_steps = tuple(step for step in self.command_steps if step != action)
                return
            self.waiting_command = action
            self.phase('WAIT_' + action.upper())
            self.wait(lambda: self.waiting_command is None, 110, action + ' command')

    def run(self, room, target, mode, command_steps, bench_marker=None):
        self.end_b_hold()
        self.command_steps = command_steps
        self.grasp_above_shelf = self.b_ray = self.b_view_marker = self.b_near_face = self.b_near_pose = None
        self.marker_choice = {}
        cfg = self.cfg
        self.closed_joint, self.open_joint, self.open_tolerance, self.b_empty_limit = attempt_settings(
            cfg, room, target, mode, self.at_b, bench_marker)
        # Bench: the fixture ID of this attempt. Course B: the box-face ID in the profile.
        self.bench_marker_id = bench_marker if self.at_b else (
            (cfg['stations'].get('B') or {}).get('align_marker') if room == 'B' else None)
        self.phase('PREPARE')
        # camera_ros publishes zero intrinsics unless camera_info_url names a calibration.
        info = self.wait(lambda: self.info, 10, cfg['camera_info'])
        if not info.k[0] > 0:
            raise ValueError(f'{cfg["camera_info"]} has no calibration (K = 0); start the camera with camera_info_url')
        if self.at_b:
            self.wait(lambda: self.lookup('odom', BASE, fresh=.5), 5, 'current bench odometry')
            self.laser()  # Validate the scan and its transform before stowing.
        else:
            self.wait(lambda: self.lookup('map', BASE), 25, 'map localization / initial pose')
            if not self.nav_state.wait_for_service(timeout_sec=5.):
                raise RuntimeError('Nav2 lifecycle service unavailable')
            ready_by = time.monotonic() + 18
            while True:
                state = self.nav_state.call_async(GetState.Request())
                self.wait(state.done, 3., 'Nav2 lifecycle response')
                if state.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
                if time.monotonic() > ready_by:
                    raise RuntimeError('Nav2 navigator inactive')
                self.pause(.25)
        for action_type, endpoint in [(FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'),
                                      (GripperCommand, '/gripper_controller/gripper_cmd')]:
            controller = ActionClient(self, action_type, endpoint)
            try:
                if not controller.wait_for_server(timeout_sec=30.):
                    raise RuntimeError(f'controller unavailable: {endpoint}')
            finally:
                controller.destroy()
        self.stow()
        start_ros = self.get_clock().now().nanoseconds
        start_wall = time.monotonic()
        self.start_ros, self.start_wall = start_ros, start_wall
        if room == 'A':
            # 12-12 user: a hand-set 2D Pose Estimate was only right the first time. Fit the stopped
            # Start sweep to /map before leaving; a poor fit is skipped and the RViz pose is kept.
            fit = self.cfg.get('relocalize_start')
            if fit and not self.cfg.get('simulation', True):
                self.relocalize('Start', fit)
            self.face_visible_start_marker()
        if bench_marker is not None:
            self.phase('BENCH_ALIGN_B')
            self.bench_marker_id = bench_marker
            self.bench_align_marker(bench_marker)
        route = (room,) if self.at_b else (room, 'C')
        legs = cfg.get('nav_via') or {}
        # 12-07 16:00 user: even when A cannot be picked, still go to C for the arrival and approach
        # points, run the place motion and withdraw the arm. Only the A station is soft.
        soft_a = room == 'A' and not self.at_b and cfg.get('continue_after_a_failure', True)
        a_failed = None
        for previous, station in zip(('Start',) + route, route):
            if station == 'C':
                self.gate('go_c')
                try:
                    if a_failed != 'NAV_A':
                        # 12-12: a blocked rear now stops the back-off with a warning (minimum 0) instead of
                        # failing the whole run while the object is held; Nav2 then plans the way to C.
                        # User 12-07: back off and leave turning room after the A pick (00:56: 0.19 m left the
                        # base near the A box and divider; RPP 'collision ahead', spin and backup cost ~31 s).
                        leave = (cfg.get('leave_retreat') or {}).get(previous)
                        self.retreat(*map(float, leave), minimum=0.) if leave else self.retreat()
                    fit = (cfg.get('relocalize_leave') or {}).get(previous)
                    if fit and not cfg.get('simulation', True):
                        self.relocalize(f'{previous}->{station}', fit)
                except (RuntimeError, ValueError) as exc:
                    if not (soft_a and a_failed) or not rclpy.ok():
                        raise
                    self.drive()
                    self.get_logger().warn(f'leaving A after the skipped pick: {exc}; navigating to C anyway')
            try:
                if not self.at_b:
                    via = legs.get(f'{previous}-{station}')
                    if via and station == 'C' and (cfg.get('leave_retreat') or {}).get(previous):
                        self.face_leg(via[0], previous, station)
                    self.navigate(station, via) if via else self.navigate(station)
                self.gate('place' if station == 'C' else 'pick')
                self.phase('OBSERVE_' + station)
                self.pause(.35)
                center, normal = self.observe(station, target, mode)
                self.phase('DOCK_' + station)
                try:
                    self.park(center, normal, station, target)
                except RuntimeError as exc:
                    # 12-07 sim and 12:24 real: C docking stopped 2.6 cm aside and the attempt ended before
                    # the place. The robot has stopped in front of the box and the arm goal is computed from
                    # the perceived marker, so try the pick/place from here; MoveIt refuses unreachable goals.
                    missed = any(key in str(exc) for key in ('docking pose missed', 'outside approach limits'))
                    if not (missed and station in ('A', 'C') and not self.at_b
                            and cfg.get('act_after_dock_miss', True)) or not rclpy.ok():
                        raise
                    self.drive()
                    self.get_logger().warn(f'{station} docking outside its limits ({exc}); '
                                           f'trying the {"place" if station == "C" else "pick"} from here')
                self.phase('PLACE' if station == 'C' else 'PICK')
                self.manipulate(station, center, normal, target)
            except (RuntimeError, ValueError) as exc:
                if not (soft_a and station == 'A') or not rclpy.ok():
                    raise
                a_failed = self.state
                self.skip_station(station, exc)
        if self.at_b:
            self.drive()
            self.phase('BENCH_HOLD')
            return
        self.get_logger().info(f'complete incl. withdrawal: ROS={(self.get_clock().now().nanoseconds-start_ros)/1e9:.2f}s '
                               f'wall={time.monotonic()-start_wall:.2f}s')
        if a_failed:
            self.get_logger().warn(f'attempt finished at C with the A pick skipped (A failed in {a_failed})')
        self.phase('DONE')

    def stop(self):
        self.drive()
        self.end_b_hold()
        self.vision_scans.clear()
        self.vision_request(False)
        self.waiting_command = None
        if self.stopping_goal or (self.pending_goal is None and self.active_goal is None):
            return
        self.stopping_goal = True
        self.next_stop_brake = time.monotonic() + .1

        def finished(result=None):
            if result is not None:
                try:
                    status = result.result().status
                    if status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED):
                        raise RuntimeError(f'unconfirmed status {status}')
                except Exception as exc:
                    self.get_logger().error(f'action stop unconfirmed: {exc}; new attempts remain blocked')
                    return
            self.pending_goal = self.active_goal = None
            self.stopping_goal = False
            self.drive()

        def cancellation_reply(reply):
            try:
                code = reply.result().return_code
                if code not in (0, 3):  # accepted, or already terminal
                    self.get_logger().error(f'action server did not confirm cancellation (code {code})')
            except Exception as exc:
                self.get_logger().error(f'action cancellation reply unavailable: {exc}')

        def cancel(response=None):
            try:
                handle = self.active_goal if response is None else response.result()
                if handle is None or not handle.accepted:
                    finished()
                    return
                self.active_goal = handle
                handle.cancel_goal_async().add_done_callback(cancellation_reply)
                handle.get_result_async().add_done_callback(finished)
            except Exception as exc:
                self.get_logger().error(f'action acceptance or stop unconfirmed: {exc}; new attempts remain blocked')

        if self.pending_goal is None:
            cancel()
        else:
            # A transport fault may precede the send-goal response. Keep the
            # response callback alive even if cancellation takes longer than 4 s.
            self.pending_goal.add_done_callback(cancel)
        try:
            self.wait(lambda: not self.stopping_goal, 4, 'action cancellation')
        except RuntimeError:
            self.get_logger().warn('still waiting for the action to stop; new attempts remain blocked')


def main():
    import sys
    parser = argparse.ArgumentParser()
    parser.add_argument('--profile', default='sim')
    parser.add_argument('--at-b', action='store_true', help='dedicated B-table pick server')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Mission(load_profile(args.profile), at_b=args.at_b)
    try:
        while rclpy.ok():
            node.spin()
            if node.next_run is not None:
                request, node.next_run = node.next_run, None
                try:
                    node.run(*request)
                except (ValueError, RuntimeError) as exc:
                    node.stop()
                    node.get_logger().error(str(exc))
                    node.phase('FAILED')
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok() and (not node.at_b or node.state != 'IDLE'):
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
