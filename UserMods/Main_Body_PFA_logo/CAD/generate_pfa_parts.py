"""Generate PrintersForAnts (PFA) logo variants of the AntHead LED parts.

Derived from the stock Micron-logo parts (same LED cavity, diffuser and shield
geometry): the Micron logo window is filled and the PFA window is cut instead.

Usage (from repo root, Python 3.10+ with trimesh, manifold3d, shapely, numpy;
optional ezdxf and cadquery for the DXF/STEP logo outlines):
    python UserMods/Main_Body_PFA_logo/CAD/generate_pfa_parts.py
"""
import math
import os
import sys

import numpy as np
import shapely.geometry as sg
import shapely.ops as so
import trimesh
from shapely import affinity

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pfa_logo  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.abspath(os.path.join(HERE, "..", "STLs"))
LOGO = dict(H=8.5, sx=1.2, web=0.6, sliver_grow_px=10)
DIFFUSER_INSET = 0.10     # stock: diffuser logo = window inset 0.1 mm
DIFFUSER_PLATE_TOP = 2.2  # stock diffuser plate thickness
DIFFUSER_LOGO_TOP = 5.2
DIFFUSER_CHAMFER = 0.2    # stock: 45 deg lead-in, 0.2 mm tall x 0.2 mm, on the logo top edge
SHIELD_PLATE_TOP = 0.7
BODIES = [("O2", "o2", d) for d in ("sf", "hf", "uhf")] + \
         [("Sherpa", "sherpa", d) for d in ("sf", "hf", "uhf")]


def section(mesh, z):
    sec = mesh.section([0, 0, 1], [0, 0, z])
    return [sg.Polygon(e[:, :2]).buffer(0) for e in sec.discrete if len(e) > 3]


def window_poly(mesh, z=1.2):
    # Micron window = the ~34 mm^2 through-hole in the logo wall.
    c = [p for p in section(mesh, z) if 25 < p.area < 45]
    assert len(c) == 1, [p.area for p in section(mesh, z)]
    return c[0]


def iou(a, b):
    return a.intersection(b).area / a.union(b).area


def match(src, dst):
    """Rigid 2D transform (optional mirror) taking polygon src onto dst."""
    cs, cd = src.centroid, dst.centroid
    s0 = affinity.translate(src, -cs.x, -cs.y)
    d0 = affinity.translate(dst, -cd.x, -cd.y)
    best = (-1, None)
    for mir in (False, True):
        s1 = affinity.scale(s0, -1 if mir else 1, 1, origin=(0, 0))
        for th in np.arange(0, 360, 1.0):
            v = iou(affinity.rotate(s1, th, origin=(0, 0)), d0)
            if v > best[0]:
                best = (v, (mir, th))
    mir, th0 = best[1]
    s1 = affinity.scale(s0, -1 if mir else 1, 1, origin=(0, 0))
    for th in np.arange(th0 - 1, th0 + 1, 0.02):
        v = iou(affinity.rotate(s1, th, origin=(0, 0)), d0)
        if v > best[0]:
            best = (v, (mir, th))
    mir, th = best[1]
    return dict(iou=best[0], mir=mir, th=th, cs=(cs.x, cs.y), cd=(cd.x, cd.y))


def apply(T, g):
    g = affinity.translate(g, -T["cs"][0], -T["cs"][1])
    g = affinity.scale(g, -1 if T["mir"] else 1, 1, origin=(0, 0))
    g = affinity.rotate(g, T["th"], origin=(0, 0))
    return affinity.translate(g, *T["cd"])


def invert(T, g):
    g = affinity.translate(g, -T["cd"][0], -T["cd"][1])
    g = affinity.rotate(g, -T["th"], origin=(0, 0))
    g = affinity.scale(g, -1 if T["mir"] else 1, 1, origin=(0, 0))
    return affinity.translate(g, *T["cs"])


def prism(poly, z0, z1):
    polys = list(poly.geoms) if hasattr(poly, "geoms") else [poly]
    parts = [trimesh.creation.extrude_polygon(p, z1 - z0) for p in polys]
    m = trimesh.util.concatenate(parts)
    m.apply_translation([0, 0, z0])
    return m


def _mitre(v):
    """Per-vertex velocity that moves every edge of ring v inwards at unit speed."""
    e = np.roll(v, -1, axis=0) - v
    n = np.stack([-e[:, 1], e[:, 0]], axis=1) / np.linalg.norm(e, axis=1)[:, None]
    n_in, n_out = np.roll(n, 1, axis=0), n
    return (n_in + n_out) / (1 + np.sum(n_in * n_out, axis=1))[:, None]


def _drop_short(v, tol):
    """Remove edges shorter than tol by cutting convex corners only (never adds material)."""
    v = list(v)
    keep = set()
    while len(v) > 4:
        k = len(v)
        short = [(np.linalg.norm(v[(i + 1) % k] - v[i]), i) for i in range(k)
                 if np.linalg.norm(v[(i + 1) % k] - v[i]) < tol and i not in keep]
        if not short:
            break
        i = min(short)[1]
        j = (i + 1) % k
        convex = [(b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) > 0
                  for a, b, c in ((v[i - 1], v[i], v[j]), (v[i], v[j], v[(j + 1) % k]))]
        if all(convex):
            v[i] = (v[i] + v[j]) / 2
            del v[j]
            keep = set()
        elif any(convex):
            del v[i if convex[0] else j]
            keep = set()
        else:
            keep.add(i)
    return np.array(v)


def chamfered_prism(poly, z0, z1, c):
    """Prism of poly from z0 to z1 with a 45 deg chamfer of size c on its top edge.

    Every edge is offset inwards as it rises, so each chamfer face is a planar 45 deg
    strip. Where a short edge (e.g. a blunted tip) shrinks to nothing before the top,
    the chamfer is split at that height and the edge's two vertices are merged.
    """
    meshes = []
    for p in (poly.geoms if hasattr(poly, "geoms") else [poly]):
        p = sg.polygon.orient(p, 1.0)  # material on the left of every ring
        rings = [_drop_short(np.asarray(r.coords[:-1]), 1e-3) for r in (p.exterior, *p.interiors)]
        verts, faces = [], []

        def add(rs, z):
            out = []
            for r in rs:
                out.append(np.arange(len(r)) + sum(len(q) for q in verts))
                verts.append(np.c_[r, np.full(len(r), z)])
            return out

        def walls(lo, hi):
            for a, b in zip(lo, hi):
                for i in range(len(a)):
                    j = (i + 1) % len(a)
                    faces.append([a[i], a[j], b[j]])
                    if b[i] != b[j]:
                        faces.append([a[i], b[j], b[i]])

        def cap(rs, idx, up):
            tv, tf = trimesh.creation.triangulate_polygon(sg.Polygon(rs[0], rs[1:]))
            flat, fidx = np.vstack(rs), np.concatenate(idx)
            near = [np.argmin(np.linalg.norm(flat - q, axis=1)) for q in tv]
            assert np.allclose(flat[near], tv), "cap triangulation added vertices"
            at = fidx[near]
            faces.extend(at[tf] if up else at[tf][:, ::-1])

        bottom = add(rings, z0)
        cap(rings, bottom, up=False)
        cur = add(rings, z1 - c)
        walls(bottom, cur)
        d = 0.0
        while d < c - 1e-9:
            s = c - d
            for r in rings:
                e = np.roll(r, -1, axis=0) - r
                length = np.linalg.norm(e, axis=1)
                rate = np.sum((np.roll(_mitre(r), -1, axis=0) - _mitre(r)) * e, axis=1) / length
                hit = rate < -1e-12
                if hit.any():
                    s = min(s, (-length[hit] / rate[hit]).min())
            new_rings, hi = [], []
            for r in rings:
                q = r + s * _mitre(r)
                gap = np.linalg.norm(np.roll(q, -1, axis=0) - q, axis=1) < 1e-6
                start = int(np.argmin(gap)) + 1  # first vertex that does not merge into its predecessor
                group = np.zeros(len(q), int)
                for k in range(1, len(q)):
                    i = (start + k) % len(q)
                    group[i] = group[(i - 1) % len(q)] + (0 if gap[(i - 1) % len(q)] else 1)
                kept = np.array([q[(start + k) % len(q)] for k in range(len(q))
                                 if k == 0 or not gap[(start + k - 1) % len(q)]])
                new_rings.append(kept)
                hi.append(group)
            d += s
            new_idx = add(new_rings, z1 - c + d)
            walls(cur, [n[g] for n, g in zip(new_idx, hi)])
            top = sg.Polygon(new_rings[0], new_rings[1:])
            ref = p.buffer(-d, join_style=2, mitre_limit=50)
            assert top.is_valid and top.symmetric_difference(ref).area < 1e-3 * ref.area, \
                "chamfer changes the logo topology"
            rings, cur = new_rings, new_idx
        cap(rings, cur, up=True)
        m = trimesh.Trimesh(np.vstack(verts), np.array(faces))
        assert m.is_watertight and m.is_volume, "chamfered prism is not a closed solid"
        meshes.append(m)
    return trimesh.util.concatenate(meshes)


def boolean(op, a, b):
    return getattr(trimesh.boolean, op)([a, b], engine="manifold")


def check(m, name):
    assert m.is_watertight and m.is_volume, name
    print(f"  {name}: watertight, vol {m.volume:.2f} mm^3")


def main():
    os.makedirs(OUT, exist_ok=True)
    logo = so.unary_union(pfa_logo.build(**LOGO))  # y-up, reads from diffuser +z
    export_logo(logo)

    led = os.path.join(REPO, "STLs", "LEDs")
    dif = trimesh.load(os.path.join(led, "[c]_diffuser_micron.stl"))
    shd = trimesh.load(os.path.join(led, "[o]_light_shield_micron_x1.stl"))

    # Diffuser frame: centre PFA on the diffuser plate.
    plate = [p for p in section(dif, 1.5) if p.area > 100][0]
    pc = plate.centroid
    W_dif = affinity.translate(logo, pc.x, pc.y)  # window outline, diffuser frame
    assert plate.buffer(-0.3).contains(W_dif)
    micron_dif = so.unary_union([p for p in section(dif, 3.0)])

    base = dif.slice_plane([0, 0, DIFFUSER_PLATE_TOP], [0, 0, -1], cap=True)
    new_dif = boolean("union", base,
                      chamfered_prism(W_dif.buffer(-DIFFUSER_INSET, join_style=2),
                                      DIFFUSER_PLATE_TOP - 0.2, DIFFUSER_LOGO_TOP,
                                      DIFFUSER_CHAMFER))
    check(new_dif, "diffuser")
    path = os.path.join(OUT, "[c]_diffuser_PFA_x1.stl")
    new_dif.export(path)
    check(trimesh.load(path), "diffuser (reloaded STL)")

    ref_body = None
    for folder, kind, duct in BODIES:
        name = f"ant_head_main_body_micron_{kind}_{duct}_x1.stl"
        body = trimesh.load(os.path.join(REPO, "STLs", "Main_Bodies", folder, "Micron", name))
        win = window_poly(body)
        T = match(win.buffer(DIFFUSER_INSET * -1, join_style=2), micron_dif)
        cav = [p for p in section(body, 2.6) if 150 < p.area < 220]
        assert len(cav) == 1
        cav_c = apply(T, cav[0]).centroid
        print(f"{folder}/{duct}: iou {T['iou']:.3f} mirror {T['mir']} rot {T['th']:.2f} "
              f"cavity->plate offset {cav_c.distance(pc):.3f} mm")
        assert T["iou"] > 0.9 and cav_c.distance(pc) < 0.3
        W_body = invert(T, W_dif)
        assert cav[0].buffer(-0.3).contains(W_body)
        zt = wall_top(body, win)
        # The stock window has a face chamfer; widen the z=0.02 outline to cover it to z=0.
        fill = win.buffer(0.35, join_style=2).union(
            section_window(body, 0.02).buffer(0.05, join_style=2))
        out = boolean("union", body, prism(fill, 0.0, zt))
        out = boolean("difference", out, prism(W_body, -1.0, zt + 0.5))
        check(out, name)
        out.export(os.path.join(OUT, name.replace("_micron_", "_PFA_")))
        if ref_body is None:
            ref_body = (win, W_body)

    # Shield: hole == Micron window (rigid transform). Fill and cut PFA window.
    hole = [p for p in section(shd, 0.3) if 25 < p.area < 45][0]
    Ts = match(ref_body[0], hole)
    print(f"shield: iou {Ts['iou']:.3f} mirror {Ts['mir']} rot {Ts['th']:.2f}")
    assert Ts["iou"] > 0.95
    W_sh = apply(Ts, ref_body[1])
    out = boolean("union", shd, prism(hole.buffer(0.3, join_style=2), 0.0, SHIELD_PLATE_TOP))
    out = boolean("difference", out, prism(W_sh, -1.0, SHIELD_PLATE_TOP + 0.01))
    check(out, "shield")
    out.export(os.path.join(OUT, "[o]_light_shield_PFA_x1.stl"))


def export_logo(logo, depth=1.0):
    """Write the printable PFA outline (window size, mm, y-up, front view)."""
    polys = list(logo.geoms) if hasattr(logo, "geoms") else [logo]
    x0, y0, x1, y1 = logo.bounds
    path = " ".join(
        "M " + " L ".join(f"{x - x0:.4f},{y1 - y:.4f}" for x, y in p.exterior.coords[:-1]) + " Z"
        for p in polys)
    with open(os.path.join(HERE, "pfa_logo.svg"), "w") as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{x1 - x0:.4f}mm" '
                f'height="{y1 - y0:.4f}mm" viewBox="0 0 {x1 - x0:.4f} {y1 - y0:.4f}">\n'
                f'<path fill="#3c9b32" d="{path}"/>\n</svg>\n')
    try:
        import ezdxf
        doc = ezdxf.new(units=4)  # mm
        for p in polys:
            doc.modelspace().add_lwpolyline(list(p.exterior.coords[:-1]), close=True)
        doc.saveas(os.path.join(HERE, "pfa_logo.dxf"))
    except ImportError:
        print("  ezdxf not installed: skipped pfa_logo.dxf")
    try:
        import cadquery as cq
        solid = None
        for p in polys:
            s = cq.Workplane("XY").polyline(list(p.exterior.coords[:-1])).close().extrude(depth)
            solid = s if solid is None else solid.union(s)
        cq.exporters.export(solid, os.path.join(HERE, "pfa_logo_window_1mm.stp"),
                            exportType="STEP")
    except ImportError:
        print("  cadquery not installed: skipped pfa_logo_window_1mm.stp")


def section_window(body, z):
    c = [p for p in section(body, z) if 25 < p.area < 60]
    assert len(c) == 1
    return c[0]


def wall_top(body, win):
    """Height of the LED-cavity floor around the window (top of logo wall)."""
    lo, hi = 1.2, 4.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if any(25 < p.area < 60 for p in section(body, mid)):
            lo = mid
        else:
            hi = mid
    return lo


if __name__ == "__main__":
    main()
