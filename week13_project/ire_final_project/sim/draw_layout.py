"""Draw a Gazebo practice attempt. Only the simulator receives the answers."""
import argparse
import math
import os
import random
import secrets
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('arena', choices=('sim', 'classroom', 'classroom_wall', 'field_125840'))
    args = parser.parse_args()
    classroom = args.arena != 'sim'
    seed = int(os.environ['IRE_DEMO_SEED']) if 'IRE_DEMO_SEED' in os.environ else secrets.randbits(32)
    rng = random.Random(seed)
    sites = sorted(rng.sample([1, 2, 3], 2)) if classroom else []
    if 'IRE_DEMO_OBSTACLES' in os.environ:
        sites = [int(s) for s in os.environ['IRE_DEMO_OBSTACLES'].split()]
        if sites and (len(sites) != 2 or len(set(sites)) != 2 or not set(sites) <= {1, 2, 3}):
            parser.error('IRE_DEMO_OBSTACLES must be empty or two different sites from 1, 2, 3')
    limits = [.25, .25]
    b_limit = .20
    if args.arena == 'field_125840':
        field = Path(__file__).resolve().parents[1] / 'config/field_125840.yaml'
        layout = yaml.safe_load(field.read_text())['classroom']
        # Keep both observed objects on the narrower measured box, including the
        # wider paper cup's rim. Support 5 mm more than the maximum object radius.
        radii = [v['radius'] for v in layout['payloads'].values()]
        limits = [layout['supports'][room]['box_shift_limit'] for room in ('A', 'C')]
        b_limit = layout['supports']['B']['width']/2 - max(radii) - .005
    offsets = []
    for key, limit in zip(('IRE_DEMO_PICK_SHIFT', 'IRE_DEMO_PLACE_SHIFT'), limits):
        maximum = min(math.floor(100*limit), 20)
        metres = rng.randint(-maximum, maximum) / 100 if classroom else 0.
        value = float(os.environ.get(key, metres))
        # The draw keeps ±20 cm so recorded seeds reproduce. Lecture 13 p14
        # also shows 25 cm, which a manual override can rehearse.
        if not math.isfinite(value) or abs(value) > limit or (not classroom and value):
            parser.error(f'{key} exceeds the range of the selected arena (±{limit:.3f} m)')
        offsets.append(value)
    swap = int(os.environ.get('IRE_DEMO_SWAP', rng.randint(0, 1) if classroom else 0))
    if swap not in (0, 1):
        parser.error('IRE_DEMO_SWAP must be 0 or 1')
    # Separate halves leave space for the open gripper between the two objects.
    left, right = (rng.randint(4, math.floor(100*b_limit)) / 100 if classroom else .06 for _ in range(2))
    print(seed, *offsets, swap, left, right, *sites)


if __name__ == '__main__':
    main()
