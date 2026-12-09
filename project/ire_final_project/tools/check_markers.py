#!/usr/bin/env python3
"""Field check before the first attempt (no motion).

Finds which OpenCV ArUco dictionary detects the printed markers in the robot
camera, and, with --size, prints the distance that camera_info gives so it can
be compared with a tape measure (a wrong calibration scales every distance).

With --centerline, a marker placed on the robot's centre line about 1 m ahead
also gives the camera's mounting yaw for the profile key camera_yaw. The
ROBOTIS description puts camera_rgb_frame on that line (y = 0).

For --level, park on level ground. Place a single marker about 1 m straight
ahead of the lens, with its centre at lens height and on a line through the
lens parallel to the robot's forward axis. The printed camera_yaw (left +)
and camera_pitch (up +) are residual radians relative to the current
base_footprint <- camera_rgb_frame TF. An already calibrated TF gives zero
residuals. A single sight line cannot measure mount roll or translation.

  python tools/check_markers.py --size 0.025
  python tools/check_markers.py --size 0.025 --centerline
  python tools/check_markers.py --level
  python tools/check_markers.py --level --nominal-rpy 0 0 0  # stock fixed TF, camera only
  python tools/check_markers.py --image level.jpg --calibration camera.yaml --level --nominal-rpy 0 0 0
  python tools/check_markers.py --image frame.jpg
"""
import math
import argparse
import sys
from collections import defaultdict

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

FAMILIES = sorted(n for n in dir(cv2.aruco) if n.startswith('DICT_'))


def level_residual(optical, forward):
    """Solve Rz(yaw) Ry(-pitch) ray = base +x expressed in the nominal RGB frame."""
    tx, ty, tz = optical
    if tz <= 0 or not np.isfinite(optical).all():
        raise ValueError('calibration marker must be in front of the camera')
    x, y, z = np.array([tz, -tx, -ty]) / np.linalg.norm(optical)
    radial = math.hypot(x, z)
    if abs(forward[2]) > radial + 1e-9:
        raise ValueError('reference direction cannot be reached with yaw and pitch; check marker setup and TF')
    pitch = math.asin(np.clip(forward[2] / radial, -1., 1.)) - math.atan2(z, x)
    turned_x = math.cos(pitch)*x - math.sin(pitch)*z
    yaw = math.atan2(forward[1], forward[0]) - math.atan2(y, turned_x)
    return math.atan2(math.sin(yaw), math.cos(yaw)), pitch


def detect(gray, size=None, k=None, d=None, level_forward=None):
    params = (cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create')
              else cv2.aruco.DetectorParameters())
    found = []
    for name in FAMILIES:
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
        if ids is None:
            continue
        for c, i in zip(corners, ids.ravel()):
            side = float(np.mean(np.linalg.norm(c[0] - np.roll(c[0], 1, axis=0), axis=1)))
            dist = yaw = residual = None
            if (size or level_forward is not None) and k is not None and min(k[0, 0], k[1, 1]) > 0:
                _, t, _ = cv2.aruco.estimatePoseSingleMarkers([c], size or 1., k, d)
                if size:
                    dist = float(np.linalg.norm(t[0, 0]))
                # Optical x is to the right. A left-turned camera sees a centre-line marker to the right.
                yaw = math.atan2(t[0, 0, 0], t[0, 0, 2])
                if level_forward is not None and len(ids) == 1:
                    residual = level_residual(t[0, 0], level_forward)
            row = (name, int(i), side, dist, yaw)
            found.append(row if level_forward is None else row + (residual,))
    return found


def report(results, frames, centerline=False, level=False):
    if not results:
        print(f'no marker in {frames} frame(s); move the marker closer to the camera centre')
        return False
    print(f'{frames} frame(s). A smaller dictionary of the same grid is a prefix of the larger one;')
    print('choose the grid (4X4, 5X5, ...) that detects the printed IDs in most frames.')
    level_rows = 0
    for (name, ident), rows in sorted(results.items(), key=lambda kv: -len(kv[1])):
        side = np.median([r[0] for r in rows])
        dists = [r[1] for r in rows if r[1] is not None]
        yaws = [r[2] for r in rows if r[2] is not None]
        extra = f'  distance {np.median(dists):.3f} m' if dists else ''
        if yaws:
            extra += f'  right of camera axis {math.degrees(np.median(yaws)):+.2f} deg'
            if centerline and not level:
                extra += f'  -> camera_yaw: {np.median(yaws):.4f}'
        if level:
            residuals = [r[3] for r in rows if len(r) > 3 and r[3] is not None]
            if residuals:
                yaw, pitch = np.median(residuals, axis=0)
                extra += f'  -> camera_yaw: {yaw:.4f}  camera_pitch: {pitch:.4f} (TF residual rad, n={len(residuals)})'
                level_rows += len(residuals)
        print(f'{name:24s} id={ident:<4d} frames={len(rows):<3d} side={side:5.1f} px{extra}')
    return not level or level_rows > 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--image', help='saved frame instead of the ROS topic')
    ap.add_argument('--topic', default='/camera/image_raw/compressed')
    ap.add_argument('--info', default='/camera/camera_info')
    ap.add_argument('--size', type=float, help='black square side in metres, for the distance check')
    ap.add_argument('--frames', type=int, default=15)
    ap.add_argument('--centerline', action='store_true',
                    help='the marker stands on the robot centre line: print camera_yaw')
    ap.add_argument('--level', action='store_true', help='marker centre is at lens height, straight ahead of lens')
    ap.add_argument('--nominal-rpy', nargs=3, type=float, metavar=('ROLL', 'PITCH', 'YAW'),
                    help='use the published base <- RGB camera roll/pitch/yaw in ROS radians instead of reading TF')
    ap.add_argument('--calibration', help='camera_info_manager calibration YAML for a saved image')
    args = ap.parse_args()
    if args.level and args.image and (not args.calibration or args.nominal_rpy is None):
        ap.error('--level on a saved image requires --calibration and --nominal-rpy')
    if args.calibration and not args.image:
        ap.error('live images use --info; --calibration applies to --image')
    if args.nominal_rpy is not None and (not args.level or not np.isfinite(args.nominal_rpy).all()):
        ap.error('--nominal-rpy requires --level and three finite ROS angles in radians')
    forward = (None if args.nominal_rpy is None else
               Rotation.from_euler('xyz', args.nominal_rpy).inv().apply([1., 0., 0.]))
    results = defaultdict(list)
    if args.image:
        gray = cv2.imread(args.image, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            ap.error('could not read --image')
        k = d = None
        if args.calibration:
            import yaml
            with open(args.calibration) as file:
                camera = yaml.safe_load(file)
            k = np.asarray(camera['camera_matrix']['data'], float).reshape(3, 3)
            d = np.asarray(camera['distortion_coefficients']['data'], float)
            if gray.shape != (camera['image_height'], camera['image_width']) or min(k[0, 0], k[1, 1]) <= 0:
                ap.error('image size or camera intrinsics do not match the calibration')
        for name, ident, *values in detect(gray, args.size, k, d, forward):
            results[name, ident].append(values)
        ok = report(results, 1, args.centerline, args.level)
        return int(args.level and not ok)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage
    rclpy.init()
    node = rclpy.create_node('field_marker_check')
    state = {'k': None, 'd': None, 'shape': None, 'frames': 0}
    tf = None
    if args.level and forward is None:
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformException, TransformListener
        tf = Buffer()
        listener = TransformListener(tf, node)

    def on_info(msg):
        state['k'], state['d'] = np.array(msg.k).reshape(3, 3), np.array(msg.d)
        state['shape'] = msg.height, msg.width

    def on_image(msg):
        nonlocal forward
        gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return
        state['frames'] += 1
        if args.level:
            if state['shape'] != gray.shape:
                return
            if forward is None:
                try:
                    q = tf.lookup_transform('base_footprint', 'camera_rgb_frame', Time()).transform.rotation
                except TransformException:
                    return
                forward = Rotation.from_quat([q.x, q.y, q.z, q.w]).inv().apply([1., 0., 0.])
        for name, ident, *values in detect(gray, args.size, state['k'], state['d'], forward):
            results[name, ident].append(values)
    node.create_subscription(CameraInfo, args.info, on_info, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, args.topic, on_image, qos_profile_sensor_data)
    try:
        while rclpy.ok() and state['frames'] < args.frames:
            rclpy.spin_once(node, timeout_sec=1.)
    except KeyboardInterrupt:
        pass
    if state['k'] is None:
        print(f'no {args.info} received')
    elif not state['k'][0, 0] > 0:
        print(f'{args.info} has K = 0: start camera_ros with camera_info_url')
    else:
        print(f'camera_info fx={state["k"][0, 0]:.1f} fy={state["k"][1, 1]:.1f} '
              f'cx={state["k"][0, 2]:.1f} cy={state["k"][1, 2]:.1f}')
    if args.level and forward is None:
        print('missing base_footprint <- camera_rgb_frame TF; supply its known --nominal-rpy for camera-only testing')
    ok = report(results, state['frames'], args.centerline, args.level)
    node.destroy_node()
    rclpy.try_shutdown()
    return int(args.level and not ok)


if __name__ == '__main__':
    sys.exit(main())
