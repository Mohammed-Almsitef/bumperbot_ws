#!/usr/bin/env python3
"""Sanity checks for a URDF produced by xacro.

    xacro urdf/bumperbot_full.urdf.xacro > /tmp/robot.urdf
    python3 tools/check_model.py /tmp/robot.urdf

Reports problems a URDF parser does not catch:
  - masses or inertias that are not physically possible
  - parts whose shapes overlap (box shapes only, approximate)
  - the lowest point of every collision, so you can see what touches the floor
  - total mass and centre of mass
  - XML comments with colon-space, which break `-p robot_description:="$(xacro ...)"`
Exit code 1 if a real problem is found.
"""
import itertools
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np


def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(origin):
    t = np.eye(4)
    if origin is not None:
        t[:3, 3] = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        t[:3, :3] = rot(*[float(v) for v in origin.get('rpy', '0 0 0').split()])
    return t


def main(path):
    text = open(path, encoding='utf-8').read()
    root = ET.fromstring(text)
    problems = 0
    parent = {j.find('child').get('link'): (j.find('parent').get('link'), tf(j.find('origin')))
              for j in root.findall('joint')}

    def world(link):
        return world(parent[link][0]) @ parent[link][1] if link in parent else np.eye(4)

    print('== masses and inertias')
    for link in root.findall('link'):
        i = link.find('inertial')
        if i is None:
            continue
        m = float(i.find('mass').get('value'))
        g = {k: float(i.find('inertia').get(k)) for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')}
        ev = np.sort(np.linalg.eigvalsh(np.array([[g['ixx'], g['ixy'], g['ixz']],
                                                   [g['ixy'], g['iyy'], g['iyz']],
                                                   [g['ixz'], g['iyz'], g['izz']]])))
        if m <= 0 or ev[0] <= 0 or ev[0] + ev[1] < ev[2] * (1 - 1e-9):
            print(f'  INVALID {link.get("name")}: mass {m}, principal moments {ev}')
            problems += 1
    print('  all valid' if not problems else '')

    def boxes(tag):
        out = []
        for link in root.findall('link'):
            for k, v in enumerate(link.findall(tag)):
                g = v.find('geometry')[0]
                t = world(link.get('name')) @ tf(v.find('origin'))
                if g.tag == 'box':
                    h = np.array([float(x) for x in g.get('size').split()]) / 2
                    pts = np.array([[a * h[0], b * h[1], c * h[2]] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
                elif g.tag == 'cylinder':
                    r, length = float(g.get('radius')), float(g.get('length'))
                    pts = np.array([[r * np.cos(a), r * np.sin(a), z]
                                    for a in np.linspace(0, 2 * np.pi, 24) for z in (-length / 2, length / 2)])
                elif g.tag == 'sphere':
                    r = float(g.get('radius'))
                    pts = np.array([[a * r, b * r, c * r] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
                else:
                    continue  # meshes are skipped
                p = (t[:3, :3] @ pts.T).T + t[:3, 3]
                out.append((link.get('name'), k, p.min(0), p.max(0)))
        return out

    print('== overlapping visual parts (different links, more than 0.5 mm deep)')
    found = False
    for (l1, _, a0, a1), (l2, _, b0, b1) in itertools.combinations(boxes('visual'), 2):
        if l1 != l2 and (np.minimum(a1, b1) - np.maximum(a0, b0) > 0.0005).all():
            print(f'  {l1} x {l2}')
            found = True
    print('  none' if not found else '')

    print('== lowest collision points (the floor is z = 0 when the root is base_footprint)')
    for name, _, lo, _ in boxes('collision'):
        if lo[2] < 0.02:
            print(f'  {name:22s} {lo[2]:+.4f} m')
            if lo[2] < -0.001:
                print('    BELOW THE FLOOR')
                problems += 1

    total, com = 0.0, np.zeros(3)
    for link in root.findall('link'):
        i = link.find('inertial')
        if i is not None:
            m = float(i.find('mass').get('value'))
            total += m
            com += m * (world(link.get('name')) @ tf(i.find('origin')))[:3, 3]
    if total:
        com /= total
        print(f'== total mass {total:.3f} kg, centre of mass x={com[0]:+.4f} y={com[1]:+.4f} z={com[2]:.4f} m')

    bad = [c for c in re.findall(r'<!--(.*?)-->', text, re.S) if ': ' in c]
    print(f'== comments with colon-space: {len(bad)}')
    problems += len(bad)

    print('RESULT:', 'OK' if not problems else f'{problems} problem(s)')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
