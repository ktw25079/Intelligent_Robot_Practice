#!/usr/bin/env python3
"""Pre-start check for the real attempt (about 6 s, robot stays still). Run by `field_run.bash start`.

Checks what broke real runs on 12-06/12-07: Pi 5 V undervoltage, controllers not active,
joint/odom/scan/image rates, camera calibration, initial pose, Nav2, stationary LiDAR noise
and the local Ollama. Prints one line per item. It never moves the robot.
12-09 user: real runs work at 1.0-1.8 Hz joint/odom, so only fatal states are [FAIL] (exit 1, field_run
asks y/N); weak-but-workable values are yellow [주의] and do not stop the start.
"""
import argparse
import json
import subprocess
import time
from urllib.request import urlopen

import numpy as np

GREEN, RED, YELLOW, RESET = '\033[1;32m', '\033[1;31m', '\033[1;33m', '\033[0m'


def pi_throttled(host, timeout):
    """Five samples of vcgencmd over ~2 s; bits 0x1 (undervoltage now) and 0x4 (throttled now)."""
    script = 'for i in 1 2 3 4 5; do vcgencmd get_throttled; vcgencmd measure_clock arm; sleep 0.4; done'
    try:
        out = subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', f'ConnectTimeout={timeout}', host, script],
                             capture_output=True, text=True, timeout=timeout + 6).stdout
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, f'SSH {host} 응답 없음 ({type(exc).__name__}) → Pi 전원·핫스팟 확인'
    values = [int(line.split('=')[1], 16) for line in out.split() if line.startswith('throttled=')]
    clocks = [int(line.split('=')[1]) / 1e6 for line in out.split() if line.startswith('frequency(')]
    if not values:
        return False, f'SSH {host} 접속 또는 vcgencmd 실패 → Pi 전원·핫스팟 확인'
    now = [v for v in values if v & 0x5]
    clock = f'{min(clocks):.0f}~{max(clocks):.0f} MHz' if clocks else '클럭 ?'
    if now:
        level = False if len(now) * 2 > len(values) else 'warn'   # mostly undervolted → LiDAR slows, Wi-Fi drops
        return level, f'현재 저전압/스로틀 {len(now)}/{len(values)}회 (0x{now[0]:x}), {clock} → Pi 전원 확인'
    return True, f'저전압 없음 (0x{values[-1]:x}, {clock})'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--profile', required=True)
    p.add_argument('--seconds', type=float, default=4.)
    p.add_argument('--pi', default='mapping-robot', help='SSH alias of the Pi; empty to skip')
    p.add_argument('--no-ollama', action='store_true')
    args = p.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState, LaserScan
    from nav_msgs.msg import Odometry
    from lifecycle_msgs.srv import GetState
    from tf2_ros import Buffer, TransformListener
    from ire_final_project.mission import BASE, load_profile

    cfg = load_profile(args.profile)
    info_topic = cfg['camera_info']
    image_topic = info_topic.rsplit('/', 1)[0] + '/image_raw/compressed'
    results = []

    def report(ok, name, detail):
        mark = {True: f'{GREEN}[ OK ]', None: f'{YELLOW}[ ?? ]', 'warn': f'{YELLOW}[주의]'}.get(ok, f'{RED}[FAIL]')
        print(f'{mark}{RESET} {name:<16} {detail}', flush=True)
        results.append(ok)

    print(f'{GREEN}>>> 시작 전 점검 (로봇은 움직이지 않음, 약 {args.seconds + 2:.0f}초){RESET}', flush=True)
    if args.pi:
        ok, detail = pi_throttled(args.pi, 4)
        report(ok, 'Pi 전원', detail)

    rclpy.init()
    node = Node('final_demo_check')
    stamps = {k: [] for k in ('joint', 'odom', 'scan', 'image')}
    scans, info = [], []
    node.create_subscription(JointState, '/joint_states', lambda m: stamps['joint'].append(time.monotonic()), 20)
    node.create_subscription(Odometry, '/odom', lambda m: stamps['odom'].append(time.monotonic()), 20)

    def on_scan(msg):
        stamps['scan'].append(time.monotonic())
        scans.append((np.asarray(msg.ranges, dtype=float), msg.range_min, msg.range_max))
    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, image_topic, lambda m: stamps['image'].append(time.monotonic()),
                             qos_profile_sensor_data)
    node.create_subscription(CameraInfo, info_topic, lambda m: info.append(m), qos_profile_sensor_data)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    begin = time.monotonic()
    while time.monotonic() - begin < args.seconds:
        rclpy.spin_once(node, timeout_sec=.05)

    # (fatal below, comfortable from). 12-09: a full A at joint/odom 1.0 Hz and image 1.2 Hz worked.
    limits = {'joint': (.5, 2.), 'odom': (.5, 2.), 'scan': (1., 2.), 'image': (.5, 5.)}
    names = {'joint': '/joint_states', 'odom': '/odom', 'scan': '/scan', 'image': image_topic}
    for key, (fatal, good) in limits.items():
        rate = len(stamps[key]) / args.seconds
        level = True if rate >= good else ('warn' if rate >= fatal else False)
        report(level, f'수신율 {key}', f'{rate:.1f} Hz (멈춤 {fatal:g} 미만, 권장 {good:g} 이상) {names[key]}')

    if info:
        report(info[-1].k[0] > 0, '카메라 보정', f'fx={info[-1].k[0]:.1f}' if info[-1].k[0] > 0 else
               'K=0 → camera_info_url 확인')
    else:
        report(False, '카메라 보정', f'{info_topic} 수신 없음 → ② 카메라 확인')

    try:
        t = tf_buffer.lookup_transform('map', BASE, rclpy.time.Time())
        q = t.transform.rotation
        yaw = np.degrees(2 * np.arctan2(q.z, q.w))
        report(True, '초기 자세', f'map 기준 x={t.transform.translation.x:+.2f} y={t.transform.translation.y:+.2f} '
               f'yaw={yaw:+.0f}°')
    except Exception:
        report(False, '초기 자세', 'map→로봇 TF 없음 → RViz 2D Pose Estimate')

    client = node.create_client(GetState, '/bt_navigator/get_state')
    if client.wait_for_service(timeout_sec=2.):
        future = client.call_async(GetState.Request())
        deadline = time.monotonic() + 3
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        label = future.result().current_state.label if future.done() and future.result() else '응답 없음'
        report(label == 'active', 'Nav2', f'bt_navigator {label}')
    else:
        report(False, 'Nav2', 'bt_navigator 서비스 없음 → ③ 스택 확인')

    try:
        from controller_manager_msgs.srv import ListControllers
        lister = node.create_client(ListControllers, '/controller_manager/list_controllers')
        if lister.wait_for_service(timeout_sec=2.):
            future = lister.call_async(ListControllers.Request())
            deadline = time.monotonic() + 3
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            states = {c.name: c.state for c in future.result().controller} if future.done() else {}
            inactive = [n for n, s in states.items() if s != 'active']
            core = ('joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller')
            fatal = [n for n in core if states.get(n) != 'active']
            report(False if fatal else ('warn' if inactive or len(states) < 5 else True), '컨트롤러',
                   f'{len(states) - len(inactive)}/{len(states)} active' +
                   (f' (멈춤: {", ".join(inactive)}) → bash field_run.bash fix' if inactive else ''))
        else:
            report(False, '컨트롤러', '/controller_manager 응답 없음 → ① 브링업 확인')
    except ImportError:
        report(None, '컨트롤러', 'controller_manager_msgs 없음, 건너뜀')

    if len(scans) >= 4:
        ranges = np.array([s[0] for s in scans[-8:]])
        valid = np.all(np.isfinite(ranges) & (ranges > .15) & (ranges < 1.0), axis=0)
        if valid.sum() >= 10:
            spread = float(np.median(ranges[:, valid].max(axis=0) - ranges[:, valid].min(axis=0)))
            report(True if spread < .01 else ('warn' if spread < .03 else False), 'LiDAR 흔들림',
                   f'정지 빔 흔들림 중앙 {spread * 100:.1f} cm (권장 1 cm 미만, 3 cm 이상 멈춤; '
                   '크면 Pi 저전압 의심, A 받침 측정이 틀어짐)')
        else:
            report(None, 'LiDAR 흔들림', '0.15~1 m 안 빔이 부족해 건너뜀')
    else:
        report(False, 'LiDAR 흔들림', f'스캔 {len(scans)}장뿐')

    if not args.no_ollama:
        try:
            with urlopen('http://127.0.0.1:11434/api/tags', timeout=2) as r:
                models = [m['name'] for m in json.load(r)['models']]
            report('llama3.2:3b' in models, 'LLM(Ollama)', ', '.join(models) or '모델 없음')
        except OSError as exc:
            report(False, 'LLM(Ollama)', f'응답 없음 ({exc}) → ollama serve')

    node.destroy_node()
    rclpy.try_shutdown()
    bad = sum(r is False for r in results)
    warn = sum(r == 'warn' for r in results)
    colour = RED if bad else (YELLOW if warn else GREEN)
    print(f'{colour}>>> 점검 끝: FAIL {bad}개, 주의 {warn}개{" (주의는 진행 가능)" if warn and not bad else ""}{RESET}',
          flush=True)
    raise SystemExit(1 if bad else 0)


if __name__ == '__main__':
    main()
