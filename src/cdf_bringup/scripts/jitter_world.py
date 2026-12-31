#!/usr/bin/env python3
"""Copy a Gazebo world while jittering each box stack.

Usage: jitter_world.py SOURCE OUTPUT OFFSET YAW_SEED SEED
OFFSET is the maximum radial displacement.  Each stack gets a random radial
offset in [0.5*OFFSET, OFFSET], so OFFSET=0.02 produces 1-2 cm offsets.
YAW is the maximum absolute yaw change.  All layers of one stack share the
same offset and yaw, so the stacks remain coherent.  Candidates whose full
rotated box footprint would leave the 3 m x 2 m table are rejected and
regenerated.
"""
import math
import random
import re
import sys
import xml.etree.ElementTree as ET


# The play area is the 3 m x 2 m Table2027 top, centred at the world origin.
PLAY_HALF_X = 1.5
PLAY_HALF_Y = 1.0
# Pierre box collision geometry: 0.11 x 0.11 x 0.32 m.
BOX_HALF = (0.055, 0.055, 0.16)
MAX_ATTEMPTS = 10000


def half_extents(roll, pitch, yaw):
    """Axis-aligned footprint half extents of the rotated box."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # R = Rz(yaw) * Ry(pitch) * Rx(roll).
    r00 = cy * cp
    r01 = cy * sp * sr - sy * cr
    r02 = cy * sp * cr + sy * sr
    r10 = sy * cp
    r11 = sy * sp * sr + cy * cr
    r12 = sy * sp * cr - cy * sr
    hx, hy, hz = BOX_HALF
    return (
        abs(r00) * hx + abs(r01) * hy + abs(r02) * hz,
        abs(r10) * hx + abs(r11) * hy + abs(r12) * hz,
    )


def inside_play_area(x, y, roll, pitch, yaw):
    hx, hy = half_extents(roll, pitch, yaw)
    return (
        x - hx >= -PLAY_HALF_X and x + hx <= PLAY_HALF_X and
        y - hy >= -PLAY_HALF_Y and y + hy <= PLAY_HALF_Y
    )


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    source, output, offset_s, yaw_s, seed_s = args[:5]
    offset = float(offset_s)
    max_yaw = float(yaw_s)
    seed = int(seed_s)
    if seed == 0:
        seed = random.SystemRandom().randrange(1, 2**31)
    rng = random.Random(seed)

    tree = ET.parse(source)
    root = tree.getroot()
    groups = {}
    pattern = re.compile(r'^stone_(\d+)_(\d+)$')
    for include in root.iter('include'):
        name = include.findtext('name', '').strip()
        match = pattern.match(name)
        if match:
            groups.setdefault(int(match.group(1)), []).append(include)

    print(f'JITTER seed={seed} offset={offset:.3f}m yaw={max_yaw:.3f}rad', flush=True)
    for stack in sorted(groups):
        first_pose = groups[stack][0].find('pose').text.split()
        base_x, base_y = float(first_pose[0]), float(first_pose[1])
        roll, pitch, base_yaw = map(float, first_pose[3:6])
        accepted = False
        attempts = 0
        while attempts < MAX_ATTEMPTS:
            attempts += 1
            magnitude = rng.uniform(0.5 * offset, offset) if offset > 0.0 else 0.0
            direction = rng.uniform(0.0, 2.0 * math.pi)
            dx = magnitude * math.cos(direction)
            dy = magnitude * math.sin(direction)
            dyaw = rng.uniform(-max_yaw, max_yaw)
            if inside_play_area(base_x + dx, base_y + dy, roll, pitch, base_yaw + dyaw):
                accepted = True
                break
        if not accepted:
            dx = dy = dyaw = 0.0
        print(
            f'  stone_{stack}: dx={dx:+.4f} dy={dy:+.4f} dyaw={dyaw:+.4f} '
            f'attempts={attempts}' + ('' if accepted else ' fallback=centre'),
            flush=True)
        for include in groups[stack]:
            pose = include.find('pose')
            values = pose.text.split()
            if len(values) != 6:
                raise SystemExit(f'Unexpected pose in stone_{stack}: {pose.text}')
            values[0] = f'{float(values[0]) + dx:.6f}'
            values[1] = f'{float(values[1]) + dy:.6f}'
            values[5] = f'{float(values[5]) + dyaw:.6f}'
            pose.text = ' '.join(values)

    tree.write(output, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    main()
