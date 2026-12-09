#!/usr/bin/env python3
"""Record independent Gazebo world poses of the payload and robot during an attempt."""
import argparse
import csv
import math
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from ire_final_project.classroom import shelf_point, station_faces
from ire_final_project.mission import load_profile


def pose_values(pose):
    q = pose.orientation
    roll = math.atan2(2 * (q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y))
    pitch = math.asin(max(-1., min(1., 2*(q.w*q.y - q.z*q.x))))
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    p = pose.position
    return [round(v, 6) for v in (p.x, p.y, p.z, roll, pitch, yaw)]


def observer_dimensions(layout, model):
    if model == 'final_A':
        return layout.get('pillar')
    kind = {'final_B_target': 'bottle', 'final_B_other': 'cup'}[model]
    return layout.get('payloads', {}).get(kind)


def upright(obj, model, dimensions=None):
    if dimensions and 'base_depth' in dimensions:
        # The tall training post has a rectangular foot, with different tipping
        # angles along x and y. Its SDF masses are proportional to part volumes.
        h, lower = dimensions['height'], dimensions['base_height']
        v0 = dimensions['base_depth']*dimensions['base_width']*lower
        v1 = dimensions['stem_width']**2 * (h-lower)
        com = (v0*lower/2 + v1*(h+lower)/2) / (v0+v1)
        vertical = math.cos(obj[3])*math.cos(obj[4])
        return (vertical > 0 and abs(com*math.sin(obj[4])/vertical) < dimensions['base_depth']/2
                and abs(com*math.tan(obj[3])) < dimensions['base_width']/2)
    if dimensions:
        radius = dimensions.get('base_radius', dimensions['radius'])
        half_height = dimensions['height']/2
    else:
        radius, half_height = (.020, .019) if model == 'final_B_other' else (.016, .030)
    return math.cos(obj[3])*math.cos(obj[4]) > math.cos(math.atan2(radius, half_height))


def on_classroom_shelf(obj, face, model, support=None, dimensions=None):
    """Check the known practice model's support and resting height after release."""
    x, y, z = obj[:3]
    dx, dy = x - face[0], y - face[1]
    depth = dx * math.cos(face[2]) + dy * math.sin(face[2])
    left = -dx * math.sin(face[2]) + dy * math.cos(face[2])
    half_height = dimensions['height']/2 if dimensions else (.019 if model == 'final_B_other' else .030)
    support = support or {'depth': .20, 'height': .20, 'width': .60}
    # For the cylindrical payload, the centre of mass projects inside the base
    # while its tilt is below atan(radius / half_height).
    return (0 <= depth <= support['depth'] and abs(left) <= support['width']/2
            and abs(z - (support['height'] + half_height)) < .005 and upright(obj, model, dimensions))


def field_gap_errors(gaps):
    errors = []
    for phase in ('PICK', 'PLACE'):
        if phase not in gaps:
            errors.append(f'{phase}: no independent Gazebo pose sample')
        elif not 0. <= gaps[phase] <= .10:
            errors.append(f'{phase}: Gazebo front-centre gap {gaps[phase]*100:.2f} cm outside 0–10 cm')
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model')
    ap.add_argument('csv_path')
    ap.add_argument('--classroom-place-shift', type=float)
    ap.add_argument('--pick-shift', type=float, default=0.)
    ap.add_argument('--arena', default='classroom')
    args = ap.parse_args()
    face = support = dimensions = None
    if args.classroom_place_shift is not None:
        cfg = load_profile(args.arena)
        layout = cfg['classroom']
        face, c_marker = station_faces(layout, 'C', args.classroom_place_shift)
        _, a_marker = station_faces(layout, 'A', args.pick_shift)
        support = layout.get('supports', {}).get('C')
        kind = {'final_B_target': 'bottle', 'final_B_other': 'cup'}.get(args.model)
        dimensions = observer_dimensions(layout, args.model)
    rclpy.init()
    node = Node('final_gazebo_observer', parameter_overrides=[Parameter('use_sim_time', value=True)])
    phase = 'WAIT'
    started = False
    started_wall = None
    released = None
    rested = None
    stayed_upright = True

    def receive(msg):
        nonlocal phase, started, started_wall, released
        phase = msg.data
        print(f'  {phase}', flush=True)
        if phase == 'RELEASED':
            released = node.get_clock().now().nanoseconds / 1e9
        if not started and (phase == 'PREPARE' or phase.startswith('NAV_')):
            started = True
            started_wall = time.monotonic()

    node.create_subscription(String, '/final/state', receive,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    record_fingers = face is not None and layout.get('measured_grid')
    fingers = [math.nan, math.nan, math.nan]
    if record_fingers:
        def record_joints(msg):
            positions = dict(zip(msg.name, msg.position))
            left = positions.get('gripper_left_joint')
            right = positions.get('gripper_right_joint')
            if left is not None or right is not None:
                stamp = msg.header.stamp
                fingers[:] = [stamp.sec + stamp.nanosec / 1e9,
                              left if left is not None else math.nan,
                              right if right is not None else math.nan]

        node.create_subscription(JointState, '/joint_states', record_joints, qos_profile_sensor_data)
    try:
        with open(args.csv_path, 'w', buffering=1) as f:
            writer = csv.writer(f)
            headers = ['sim_s', 'wall_s', 'phase', 'obj_x', 'obj_y', 'obj_z', 'obj_roll',
                       'obj_pitch', 'obj_yaw', 'robot_x', 'robot_y', 'robot_yaw']
            if record_fingers:
                headers.extend(['joint_stamp_s', 'gripper_left_m', 'gripper_right_m'])
            writer.writerow(headers)
            begin = time.monotonic()
            finished = False
            measured_gaps = {}

            def sample(message):
                nonlocal finished, rested, stayed_upright
                try:
                    obj = pose_values(message.pose[message.name.index(args.model)])
                    base = pose_values(message.pose[message.name.index('turtlebot3_manipulation_system')])
                except ValueError:
                    return  # The factory may still be spawning a model.
                now = node.get_clock().now().nanoseconds / 1e9
                row = [round(now, 3), round(time.monotonic() - begin, 3),
                       phase, *obj, *base[:2], base[5]]
                if record_fingers:
                    row.extend(round(value, 6) for value in fingers)
                writer.writerow(row)
                if face is not None and phase in ('PICK', 'PLACE') and phase not in measured_gaps:
                    # Ground truth for the observer only. The mission has no access to these poses.
                    fx = base[0] + cfg['front_x']*math.cos(base[5])
                    fy = base[1] + cfg['front_x']*math.sin(base[5])
                    radius = 0.
                    if phase == 'PLACE':
                        tx, ty = shelf_point(c_marker, depth=-.001)
                    elif args.model == 'final_A':
                        tx, ty = shelf_point(a_marker, depth=-.001)
                    else:
                        tx, ty = obj[:2]
                        radius = cfg['stations']['B']['center_to_front'][kind]
                    gap = math.hypot(tx-fx, ty-fy) - radius
                    print(f'{phase} Gazebo world front-centre gap: {gap*100:.2f} cm '
                          f'(first pose sample in phase)', flush=True)
                    measured_gaps[phase] = gap
                if face is not None and released is not None:
                    stayed_upright = stayed_upright and upright(obj, args.model, dimensions)
                    if now >= released + 2.:
                        rested = stayed_upright and rested is not False and on_classroom_shelf(
                            obj, face, args.model, support, dimensions)
                if started and phase in ('DONE', 'FAILED'):
                    finished = True

            node.create_subscription(ModelStates, '/final_sim/model_states', sample, qos_profile_sensor_data)
            while rclpy.ok() and not finished:
                rclpy.spin_once(node, timeout_sec=.5)
                if started_wall is not None and time.monotonic() - started_wall > 300:
                    raise SystemExit(f'5분 경과. 마지막 시뮬레이션 단계 {phase}')
                if not started and time.monotonic() - begin > 150:
                    raise SystemExit(f'시작 명령을 기다리다 중단. 마지막 단계 {phase}')
        errors = []
        if face is not None and layout.get('measured_grid'):
            errors.extend(field_gap_errors(measured_gaps))
        if face is not None:
            if not rested:
                errors.append('Gazebo payload did not remain standing on shelf C after release + 2 s')
            elif phase == 'DONE':
                print('Gazebo payload standing on shelf C from release + 2 s through DONE')
        if errors:
            print('\n'.join(errors), flush=True)
        if errors or phase == 'FAILED':
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
