#!/usr/bin/env python3
"""Generate meshes/bottom_plate.stl, the round bottom plate with a notch on each side for the wheels.

The plate is centred on its own frame, its thickness along z. Every size is in metres and must match
the properties at the top of urdf/bumperbot_full.urdf.xacro. Run it again after changing them:
    python3 tools/make_bottom_plate.py --radius 0.10 --thickness 0.003 --notch-half-length 0.04 --notch-inner-y 0.067
"""
import argparse
import math
import os
import struct


def outline(radius, notch_half_length, notch_inner_y, arc_step=math.radians(3)):
    """Counter-clockwise outline of a circle with a rectangular notch cut from the +y and -y sides."""
    def arc(a0, a1):
        n = max(1, int(abs(a1 - a0) / arc_step))
        return [(radius * math.cos(a0 + (a1 - a0) * i / n), radius * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]

    # angles where the notch sides x = +-notch_half_length meet the circle
    a = math.asin(math.sqrt(radius ** 2 - notch_half_length ** 2) / radius)  # angle of (+hl, +y) from the x axis
    pts = []
    pts += arc(-a, a)                                   # right side of the plate (front, +x)
    pts += [(notch_half_length, notch_inner_y), (-notch_half_length, notch_inner_y)]  # left notch (+y)
    pts += arc(math.pi - a, math.pi + a)                # rear of the plate (-x)
    pts += [(-notch_half_length, -notch_inner_y), (notch_half_length, -notch_inner_y)]  # right notch (-y)
    return pts


def triangulate(poly):
    """Ear clipping for a simple counter-clockwise polygon, returns index triples."""
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])

    def inside(p, a, b, c):
        return cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0

    idx = list(range(len(poly)))
    tris = []
    while len(idx) > 3:
        for k in range(len(idx)):
            i, j, l = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = poly[i], poly[j], poly[l]
            if cross(a, b, c) <= 1e-12:
                continue
            if any(inside(poly[m], a, b, c) for m in idx if m not in (i, j, l)):
                continue
            tris.append((i, j, l))
            idx.pop(k)
            break
        else:
            raise RuntimeError("triangulation failed, check the outline")
    tris.append(tuple(idx))
    return tris


def write_stl(path, triangles):
    with open(path, "wb") as f:
        f.write(b"bumperbot bottom plate".ljust(80, b" "))
        f.write(struct.pack("<I", len(triangles)))
        for v0, v1, v2 in triangles:
            u = [v1[i] - v0[i] for i in range(3)]
            w = [v2[i] - v0[i] for i in range(3)]
            n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
            ln = math.sqrt(sum(x * x for x in n)) or 1.0
            f.write(struct.pack("<12fH", *[x / ln for x in n], *v0, *v1, *v2, 0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--radius", type=float, default=0.10)
    ap.add_argument("--thickness", type=float, default=0.003)
    ap.add_argument("--notch-half-length", type=float, default=0.04)
    ap.add_argument("--notch-inner-y", type=float, default=0.067)
    ap.add_argument("--density", type=float, default=1190.0, help="kg/m^3, acrylic is about 1190")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "meshes", "bottom_plate.stl"))
    args = ap.parse_args()

    poly = outline(args.radius, args.notch_half_length, args.notch_inner_y)
    h = args.thickness / 2
    top = [(x, y, h) for x, y in poly]
    bot = [(x, y, -h) for x, y in poly]
    tris = []
    for i, j, k in triangulate(poly):
        tris.append((top[i], top[j], top[k]))   # faces up
        tris.append((bot[i], bot[k], bot[j]))   # faces down
    for i in range(len(poly)):                  # side walls, facing out
        j = (i + 1) % len(poly)
        tris.append((bot[i], bot[j], top[j]))
        tris.append((bot[i], top[j], top[i]))
    write_stl(os.path.abspath(args.out), tris)
    print("wrote", os.path.abspath(args.out), len(tris), "triangles")

    # exact mass and inertia of the notched plate (area moments by Green's theorem), for the xacro file
    area = ix = iy = 0.0
    for i in range(len(poly)):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
        c = x0 * y1 - x1 * y0
        area += c / 2
        iy += c * (x0 * x0 + x0 * x1 + x1 * x1) / 12
        ix += c * (y0 * y0 + y0 * y1 + y1 * y1) / 12
    t, rho = args.thickness, args.density
    m = rho * area * t
    print("paste into urdf/bumperbot_full.urdf.xacro:")
    print('  <xacro:property name="bottom_plate_mass" value="%.4f"/>' % m)
    for axis, value in (("ixx", rho * t * ix + m * t * t / 12), ("iyy", rho * t * iy + m * t * t / 12),
                        ("izz", rho * t * (ix + iy))):
        print('  <xacro:property name="bottom_plate_%s" value="%.4e"/>' % (axis, value))


if __name__ == "__main__":
    main()
