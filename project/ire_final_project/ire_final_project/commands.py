"""Send a project command and wait for the coordinator to accept it."""
import argparse
import json
import time
import uuid


def publish(cmd):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    own_context = not rclpy.ok()
    if own_context:
        rclpy.init()
    node = Node('final_language_command')
    try:
        key = uuid.uuid4().hex
        acknowledgements = []
        def on_result(msg):
            response = json.loads(msg.data)
            if response.get('command_id') == key:
                acknowledgements.append(response)
        prefix = '/final/bench' if cmd.get('at_b') else '/final'
        node.create_subscription(String, prefix + '/command_result', on_result,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        pub = node.create_publisher(String, prefix + '/command', 10)
        deadline = time.monotonic() + 5
        while not pub.get_subscription_count() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not pub.get_subscription_count():
            raise RuntimeError(f'no mission subscriber on {prefix}/command in this ROS domain')
        settle = time.monotonic() + .5
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=.05)
        if cmd.get('at_b') and pub.get_subscription_count() != 1:
            raise RuntimeError('expected one B-table mission subscriber before sending the command')
        pub.publish(String(data=json.dumps(dict(cmd, command_id=key))))
        deadline = time.monotonic() + 5
        while not acknowledgements and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not acknowledgements or not acknowledgements[0]['accepted']:
            raise RuntimeError(f'mission did not acknowledge acceptance: {acknowledgements}')
        print('Mission accepted:', acknowledgements[0]['state'], flush=True)
    finally:
        node.destroy_node()
        if own_context:
            rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenario", choices=["A", "B"])
    parser.add_argument("--target", default="")
    parser.add_argument("--vision", choices=["sam", "yolo", "hybrid"], default="sam")
    parser.add_argument("--guided", action="store_true")
    parser.add_argument("--at-b", action="store_true",
                        help="pick the selected bottle or cup starting in front of the B table")
    parser.add_argument("--at-a", action="store_true",
                        help="pick the A object starting in front of its marker (no map, no travel; holds it)")
    parser.add_argument("--bench-marker", type=int, metavar="ID",
                        help="printed B-table marker for optional alignment before selecting the object")
    parser.add_argument("--check-profile", metavar="FILE", help="check PREPARE values offline and exit")
    args = parser.parse_args()
    if args.scenario == 'B' and not args.target.strip():
        parser.error('B requires --target')
    if args.scenario == 'A' and args.guided:
        parser.error('--guided requires B')
    if args.at_b and (args.scenario != 'B' or args.target.strip().lower() not in ('bottle', 'cup') or args.guided):
        parser.error('--at-b requires B --target bottle or cup without --guided')
    if args.at_a and (args.scenario != 'A' or args.at_b):
        parser.error('--at-a requires A without --at-b')
    # The mission's at-station mode (no travel, hold after the pick) serves both practices.
    at_a = vars(args).pop('at_a')
    args.at_b = args.at_b or at_a
    if args.bench_marker is not None and (not args.at_b or args.bench_marker < 0):
        parser.error('--bench-marker requires --at-b and a nonnegative printed marker ID')
    profile = vars(args).pop('check_profile')
    if profile:
        from .mission import attempt_settings, load_profile
        try:
            cfg = load_profile(profile)
            attempt_settings(cfg, args.scenario, args.target.strip().lower(), args.vision,
                             args.at_b, args.bench_marker)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            parser.exit(1, f'{exc}\n')
        print('PREPARE 파일 설정값 통과. 센서·동작은 현장 확인 대상입니다.')
        return
    publish(dict(action="start", **vars(args)))
