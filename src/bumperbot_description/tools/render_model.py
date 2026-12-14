#!/usr/bin/env python3
"""Draw a URDF (box, cylinder, sphere and the bottom plate mesh) with matplotlib, no ROS needed.

    xacro urdf/bumperbot_full.urdf.xacro > /tmp/robot.urdf
    python3 tools/render_model.py /tmp/robot.urdf docs/bumperbot_full.png             three views with axes
    python3 tools/render_model.py /tmp/robot.urdf robot.png --view persp               one clean view for slides
    python3 tools/render_model.py /tmp/robot.urdf plate.png --view top                 bottom layer from above

The notch sizes of the bottom plate are read from urdf/bumperbot_full.urdf.xacro.
"""
import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from make_bottom_plate import outline  # noqa: E402

BG = '#FBFAF6'


def xacro_property(name):
    src = open(os.path.join(HERE, '..', 'urdf', 'bumperbot_full.urdf.xacro'), encoding='utf-8').read()
    return float(re.search(rf'name="{name}" value="([^"]+)"', src).group(1))


def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(o):
    t = np.eye(4)
    if o is not None:
        t[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
        t[:3, :3] = rot(*[float(v) for v in o.get('rpy', '0 0 0').split()])
    return t


def prism(pts2d, h):
    n = len(pts2d)
    top = np.c_[pts2d, np.full(n, h / 2)]
    bot = np.c_[pts2d, np.full(n, -h / 2)]
    return [top, bot] + [np.array([bot[i], bot[(i + 1) % n], top[(i + 1) % n], top[i]]) for i in range(n)]


def cyl(r, h, n=28):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return prism(np.c_[r * np.cos(a), r * np.sin(a)], h)


def box(x, y, z):
    v = np.array([[sx * x / 2, sy * y / 2, sz * z / 2] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return [v[i] for i in [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]]


def sph(r):
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 14), np.linspace(0, np.pi, 8))
    p = np.stack([r * np.cos(u) * np.sin(v), r * np.sin(u) * np.sin(v), r * np.cos(v)], -1)
    return [np.array([p[i, j], p[i, j + 1], p[i + 1, j + 1], p[i + 1, j]]) for i in range(7) for j in range(13)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('urdf')
    ap.add_argument('png')
    ap.add_argument('--view', choices=['all', 'persp', 'top'], default='all')
    a = ap.parse_args()

    root = ET.parse(a.urdf).getroot()
    mats = {m.get('name'): [float(v) for v in m.find('color').get('rgba').split()]
            for m in root.iter('material') if m.find('color') is not None}
    parent = {j.find('child').get('link'): (j.find('parent').get('link'), tf(j.find('origin')))
              for j in root.findall('joint')}

    def world(link):
        return world(parent[link][0]) @ parent[link][1] if link in parent else np.eye(4)

    plate = outline(xacro_property('plate_radius'), xacro_property('notch_half_length'),
                    xacro_property('notch_inner_y'))
    thickness = xacro_property('plate_thickness')

    views = {'persp': [(16, -55, '')], 'top': [(90, -90, '')]}.get(
        a.view, [(18, -60, 'perspective'), (0, -90, 'side, from the right'),
                 (90, -90, 'bottom plate from above (upper layers hidden)')])
    fig = plt.figure(figsize=(20, 7) if a.view == 'all' else (8, 8), dpi=110, facecolor=BG)
    for k, (el, az, title) in enumerate(views):
        ax = fig.add_subplot(1, len(views), k + 1, projection='3d', facecolor=BG)
        top_only = a.view == 'top' or (a.view == 'all' and k == 2)
        for link in root.findall('link'):
            w = world(link.get('name'))
            if top_only and w[2, 3] > 0.06:
                continue
            for vis in link.findall('visual'):
                g = vis.find('geometry')[0]
                t = w @ tf(vis.find('origin'))
                if g.tag == 'box':
                    faces = box(*map(float, g.get('size').split()))
                elif g.tag == 'cylinder':
                    faces = cyl(float(g.get('radius')), float(g.get('length')))
                elif g.tag == 'sphere':
                    faces = sph(float(g.get('radius')))
                elif g.tag == 'mesh' and g.get('filename').endswith('bottom_plate.stl'):
                    faces = prism(np.array(plate), thickness)
                else:
                    continue
                faces = [(t[:3, :3] @ f.T).T + t[:3, 3] for f in faces]
                m = vis.find('material')
                col = mats.get(m.get('name'), [0.6] * 4) if m is not None else [0.6] * 4
                edge = (0, 0, 0, 0.15) if g.tag != 'mesh' else (0.4, 0.45, 0.5, 0.25)
                ax.add_collection3d(Poly3DCollection(faces, facecolor=col[:3], alpha=col[3],
                                                     edgecolor=edge, linewidths=0.3))
        if a.view != 'top':
            gx, gy = np.meshgrid(np.linspace(-0.13, 0.13, 2), np.linspace(-0.13, 0.13, 2))
            ax.plot_surface(gx, gy, np.zeros_like(gx), color=(0.85, 0.85, 0.82), alpha=0.5)
        lim = 0.13 if a.view == 'all' else 0.105
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_zlim(0, {'all': 0.26, 'persp': 0.21, 'top': 0.06}[a.view])
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(el, az)
        if a.view == 'all':
            ax.set_title(title)
            ax.set_xlabel('x (forward)')
            ax.set_ylabel('y (left)')
            ax.set_zlabel('z')
        else:
            ax.set_axis_off()
    plt.tight_layout()
    plt.savefig(a.png, facecolor=fig.get_facecolor(), bbox_inches='tight', pad_inches=0.05)


if __name__ == '__main__':
    main()
