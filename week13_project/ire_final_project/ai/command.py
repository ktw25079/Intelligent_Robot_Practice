#!/usr/bin/env python3
"""Korean text or Whisper audio -> local Llama -> a validated project command."""
import argparse
import json
import re
import select
import sys
import time
from functools import lru_cache
from urllib.request import Request, urlopen


PROMPT = """한국어 이동 로봇의 명령을 한 개의 JSON으로 번역해라.
A 또는 B 지점으로 출발하는 명령은 action=start, scenario=A/B. 물체가 명시되면 target에
영문 COCO 이름을 써라(물병=bottle, 컵=cup). 물체를 말하지 않으면 target은 빈 문자열.
물체를 집으라는 말은 pick, C 지점으로 가라는 말은 go_c, 물체를 내려놓으라는 말은 place.
무관한 명령, 부정문, 불확실한 말은 unknown. start 외의 scenario와 target은 빈 문자열.
예: B 지점에서 물병을 찾아줘 -> {"action":"start","scenario":"B","target":"bottle"}
비 지점에서 컵을 찾아 주세요 -> {"action":"start","scenario":"B","target":"cup"}
물병 잡아 -> {"action":"pick","scenario":"","target":""}
C 지점으로 이동해 -> {"action":"go_c","scenario":"","target":""}
컵을 내려놔 -> {"action":"place","scenario":"","target":""}"""

SCHEMA = {'type': 'object', 'properties': {
    'action': {'type': 'string', 'enum': ['start', 'pick', 'go_c', 'place', 'unknown']},
    'scenario': {'type': 'string', 'enum': ['', 'A', 'B']}, 'target': {'type': 'string'}},
    'required': ['action', 'scenario', 'target'], 'additionalProperties': False}
TARGET_WORDS = {'cup': r'컵|머그|cup', 'bottle': r'물\s*병|생수|페트\s*병|bottle'}
ROUTE_PROMPT = """Classify the operator's Korean navigation command by its actual destination.
Use go_a for a request to move to station A, go_b for station B, go_c for station C.
Examples: "A 지점으로 가" -> go_a; "B 지점으로 가" -> go_b; "C 지점으로 가" -> go_c.
The letters may be written in Hangul: 에이 = A, 비 = B, 씨 or 시 = C.
"에이 지점으로 가" -> go_a; "비 지점으로 가" -> go_b; "씨 지점으로 가" -> go_c; "시 지점으로 가줘" -> go_c.
Use unknown for negations, questions, unclear destinations or other actions."""
ROUTE_SCHEMA = {'type': 'object', 'properties': {'action': {'type': 'string',
                'enum': ['go_a', 'go_b', 'go_c', 'unknown']}}, 'required': ['action']}


def interpret(text, args):
    payload = {'model': args.model, 'format': ROUTE_SCHEMA if args.text_route else SCHEMA,
               'stream': False, 'options': {'temperature': 0}, 'messages': [
                   {'role': 'system', 'content': ROUTE_PROMPT if args.text_route else PROMPT},
                   {'role': 'user', 'content': text}]}
    request = Request('http://127.0.0.1:11434/api/chat', data=json.dumps(payload).encode(),
                      headers={'Content-Type': 'application/json'})
    with urlopen(request, timeout=60) as response:
        raw = json.load(response)['message']['content']
    print('Llama:', raw, flush=True)
    data = json.loads(raw)
    action = data['action']
    if args.text_route and action in ('go_a', 'go_b'):
        # 12-07 16:00 user: scenario A is also started by the LLM ("A 지점으로 가"), then "C 지점으로 가".
        data = {'scenario': action[-1].upper()}
        action = 'start'
    if re.search(r'하지\s*마|하지\s*말|가지\s*마|잡지\s*마|놓지\s*마|말아|말고', text):
        raise ValueError('negated or compound instruction')
    if action == 'start':
        room = data.get('scenario')
        room_patterns = {'A': r'(?<![a-z])a(?![a-z])|에이', 'B': r'(?<![a-z])b(?![a-z])|비\s*(방|지점|구역|로|에)'}
        heard = [key for key, pattern in room_patterns.items() if re.search(pattern, text, re.I)]
        if heard != [room] or (room == 'A' and args.guided):
            raise ValueError('unclear room or guided mode requested for A')
        if getattr(args, 'expect_start', None) and room != args.expect_start:
            raise ValueError(f'지정된 출발 시나리오는 {args.expect_start}입니다')
        target = (data.get('target') or '').strip().lower()
        if args.target and target and target != args.target:
            raise ValueError(f'heard target {target!r} differs from requested {args.target!r}')
        target = target or args.target or ''
        if room == 'B':
            from ultralytics.utils import ROOT, YAML
            names = YAML.load(ROOT / 'cfg/datasets/coco8.yaml')['names'].values()
            if target not in names:
                raise ValueError('B requires the assigned COCO class in the start command')
        return dict(action=action, scenario=room, target=target, guided=args.guided,
                    wait_for_c=args.text_route, vision=args.vision)
    evidence = {'pick': r'잡|집|들어|줍|주워|pick', 'go_c': r'(?<![a-z])c(?![a-z])|[씨시]\s*(지점|로|구역)',
                'place': r'놓|놔|내려|둬|두어|place'}
    if action not in evidence or not re.search(evidence[action], text, re.I):
        raise ValueError('unrecognized instruction')
    if action == 'go_c' and not re.search(r'이동|출발|가자|가줘|가\s*줘|가세요|가\s*주|가라|가요|갑시다|가\s*$|go\b', text, re.I):
        raise ValueError('C destination needs a movement command')
    return {'action': action}


@lru_cache(maxsize=1)
def whisper_model(name):
    import whisper
    return whisper.load_model(name)


def transcript(args, live=False):
    if args.text is not None and not live:
        return args.text.strip()
    import torch
    model = whisper_model(args.whisper_model)
    if args.mic or live:
        import sounddevice as sd
        from whisper.audio import SAMPLE_RATE
        try:
            rate = round(sd.query_devices(kind='input')['default_samplerate'])
            print(f'지금 말하세요 ({args.seconds:g}초 녹음, {rate} Hz)', flush=True)
            sample = sd.rec(round(args.seconds * rate), samplerate=rate, channels=1, dtype='float32')
            sd.wait()
        except sd.PortAudioError as exc:
            raise RuntimeError(f'Microphone input unavailable: {exc}') from exc
        source = sample[:, 0].copy()
        if rate != SAMPLE_RATE:
            from scipy.signal import resample_poly
            source = resample_poly(source, SAMPLE_RATE, rate)
    else:
        source = args.audio
    return model.transcribe(source, language='ko', task='transcribe',
                            initial_prompt='지능로봇 실습. A 지점, B 지점, C 지점, 물병, 컵, 선반.',
                            condition_on_previous_text=False,
                            fp16=torch.cuda.is_available())['text'].strip()


def read_command(args, expected=None, live=False):
    for attempt in range(3 if (args.mic or live) else 1):
        text = transcript(args, live=live)
        source = '텍스트 명령' if args.text is not None and not live else 'Whisper 전사'
        print(f'{source}: {text}', flush=True)
        try:
            if not text:
                raise ValueError('명령이 비어 있습니다')
            cmd = interpret(text, args)
            if expected and cmd['action'] != expected:
                raise ValueError(f'이 단계에서 기다리는 명령은 {expected}입니다')
            named = {name for name, pattern in TARGET_WORDS.items() if re.search(pattern, text, re.I)}
            if args.target in TARGET_WORDS and named and named != {args.target}:
                raise ValueError('지정한 물체와 명령의 물체가 다릅니다')
            if cmd['action'] == 'start' and args.expect_start:
                if cmd['scenario'] != args.expect_start:
                    raise ValueError(f'지정된 출발 시나리오는 {args.expect_start}입니다')
                if args.target in TARGET_WORDS and not named and not args.text_route:
                    raise ValueError('출발 명령에 지정 물체 이름도 말해 주세요')
            print('Validated:', json.dumps(cmd, ensure_ascii=False), flush=True)
            return cmd
        except ValueError as exc:
            if attempt == 2 or not (args.mic or live):
                raise
            print(f'{exc}. 같은 명령을 다시 말해 주세요.', flush=True)


def typed_command(args, expected, phrase, deadline=None):
    while True:
        print(f'지금 입력하세요. 예시  “{phrase}”', flush=True)
        if deadline is not None and not select.select([sys.stdin], [], [], max(0., deadline-time.monotonic()))[0]:
            raise RuntimeError('텍스트 명령 입력 시간이 지났습니다')
        typed = argparse.Namespace(**vars(args))
        typed.text = input().strip()
        try:
            return read_command(typed, expected=expected)
        except ValueError as exc:
            print(f'{exc}. 다시 입력해 주세요.', flush=True)


def report_until_done(node, events, seconds=300):
    """Print the mission phases (e.g. A_SKIPPED, PLACE, DONE) so the operator sees the attempt finish."""
    import rclpy
    deadline = time.monotonic() + seconds
    running = False  # the latched first message may still be the previous attempt's DONE
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.5)
        while events:
            state = events.pop(0)
            if state in ('DONE', 'FAILED', 'IDLE') and not running:
                continue
            running = True
            print('미션 단계:', state, flush=True)
            if state in ('DONE', 'FAILED'):
                return


def watch_phases():
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('final_phase_watch')
    events = []
    node.create_subscription(String, '/final/state', lambda msg: events.append(msg.data),
                             QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        report_until_done(node, events)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def follow_commands(args):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    from ire_final_project.commands import publish
    rclpy.init()
    node = rclpy.create_node('final_guided_commands')
    events = []
    node.create_subscription(String, '/final/state', lambda msg: events.append(msg.data),
                             QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    word = '컵' if args.target == 'cup' else '물병'
    stages = {'WAIT_PICK': ('pick', f'{word}을 잡아 주세요'),
              'WAIT_GO_C': ('go_c', 'C 지점으로 이동해 주세요'),
              'WAIT_PLACE': ('place', f'{word}을 내려놓아 주세요')}
    if args.text_route:
        stages = {'WAIT_GO_C': ('go_c', 'C 지점으로 가')}
    try:
        deadline = time.monotonic() + 300
        while rclpy.ok() and stages:
            if time.monotonic() >= deadline:
                raise RuntimeError('5분 안에 다음 명령 단계에 도착하지 못했습니다')
            rclpy.spin_once(node, timeout_sec=.5)
            while events:
                state = events.pop(0)
                if state == 'FAILED':
                    raise RuntimeError('mission failed before the remaining command stages')
                if state in stages:
                    action, phrase = stages.pop(state)
                    if (args.mixed or args.text_route) and action == 'go_c':
                        print(state, flush=True)
                        publish(typed_command(args, action, phrase, min(deadline, time.monotonic()+95)))
                    else:
                        print(f'{state} 음성 예시  “{phrase}”', flush=True)
                        publish(read_command(args, expected=action, live=True))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--text')
    source.add_argument('--text-route', action='store_true', help='type B departure, then type C departure after picking')
    source.add_argument('--audio')
    source.add_argument('--mic', action='store_true')
    p.add_argument('--seconds', type=float, default=4)
    p.add_argument('--vision', choices=['sam', 'yolo', 'hybrid'], default='sam')
    p.add_argument('--guided', action='store_true')
    p.add_argument('--target', help='assigned COCO class, e.g. bottle or cup')
    p.add_argument('--expect-start', choices=('A', 'B'), help='only accept a start for this scenario')
    p.add_argument('--follow', action='store_true', help='listen at each guided B stage in this terminal')
    p.add_argument('--mixed', action='store_true', help='type the start and C commands, speak pick and place')
    p.add_argument('--model', default='llama3.2:3b')
    p.add_argument('--whisper-model', default='base')
    p.add_argument('--dry-run', action='store_true')
    args = p.parse_args()
    if args.text_route and (args.expect_start not in ('A', 'B') or (args.expect_start == 'B' and not args.target)
                            or args.guided or args.follow or args.mixed):
        p.error('--text-route needs --expect-start A, or B with --target, and handles its own C command')
    if not 0 < args.seconds <= 60:
        p.error('--seconds must be in (0, 60]')
    if args.follow and (not args.guided or args.dry_run or args.expect_start != 'B'):
        p.error('--follow needs --guided --expect-start B and an active mission')
    if args.mixed and (not args.follow or args.text is None):
        p.error('--mixed needs --text for the start and --guided --follow for the later stages')
    try:
        if args.mic and args.expect_start == 'B':
            word = '컵' if args.target == 'cup' else '물병'
            print(f'출발 음성 예시  “B 지점에서 {word}을 찾아 주세요”', flush=True)
        then = None
        if args.text_route:
            cmd = typed_command(args, 'start', f'{args.expect_start} 지점으로 가')
            if args.expect_start == 'A':
                # 12-07 user: "A 지점으로 가" then "C 지점으로 가", both read by the LLM. Lecture p12 allows
                # in-run commands only in scenario 2, so A takes both before it leaves Start; the mission
                # keeps the C command and never stops at WAIT_GO_C.
                print('C 명령도 출발 전에 받습니다. 두 번째 명령을 입력하면 로봇이 출발합니다.', flush=True)
                then = typed_command(args, 'go_c', 'C 지점으로 가')
        else:
            cmd = read_command(args, expected='start' if args.expect_start else None)
        if not args.dry_run:
            from ire_final_project.commands import publish
            publish(cmd)
            if then is not None:
                publish(then)
                watch_phases()
            elif args.follow or args.text_route:
                follow_commands(args)
    except (ValueError, KeyError, OSError, RuntimeError, EOFError) as exc:
        p.exit(1, f'Command not sent: {exc}\n')


if __name__ == '__main__':
    main()
