"""PrintersForAnts logo, redrawn for printing in the AntHead LED window.

The source artwork has hairline gaps (~0.2 mm at window scale), which can't be
printed. This module redraws it from a clean, symmetric vector trace: the
silhouette is split into nearest-piece (Voronoi) cells, so every gap
centerline is a true bisector. Each cell is then inset by web/2, which gives
constant-width webs and keeps the original piece layout.

Coordinates of the returned shapes: mm, y-up, logo centred on (0, 0), reading
correctly when viewed from the front of the toolhead.
"""
import numpy as np
import shapely
import shapely.geometry as sg
import shapely.ops as so
from shapely import affinity
from shapely.strtree import STRtree

# Clean symmetric left-half trace of the source image, px (u = x - 96, v = -y).
BAND_L = [(0, -173.5), (-33.5, -153), (-72.5, -48), (-21.5, -18), (-46.5, -55),
          (-46.5, -59), (-16.5, -139), (0, -149.5)]
HEAD_L = [(0, -143.5), (-12.5, -136), (-38.5, -65), (-2, -43.5)]
SLIVER_L = [(-50, -138), (-62, -131), (-62.5, -87), (-46.5, -127.5)]
LEG_L = [(-26.5, -196), (-57, -178), (-44.5, -137), (-35, -160), (-39.5, -176), (-27, -194)]
SRC_HEIGHT_PX = 180.0


def _sym(half):
    right = [(-u, v) for u, v in reversed(half) if u != 0]
    return sg.Polygon(half + right).buffer(0)


def _mirror(p):
    return affinity.scale(p, -1, 1, origin=(0, 0))


def source_pieces_px(sliver_grow_px=0.0):
    # Printability deviation: push the slivers' outer edge outward.
    sv = [(u - sliver_grow_px, v) if u <= -62 else (u, v) for u, v in SLIVER_L]
    sl, lg = sg.Polygon(sv), sg.Polygon(LEG_L)
    return [_sym(BAND_L), _sym(HEAD_L), sl, _mirror(sl), lg, _mirror(lg)]


def build(H=9.6, sx=1.1, web=0.6, outer=0.1, blunt=0.2, gap_close_px=4.0, sliver_grow_px=6.0):
    """Return list of 6 printable logo pieces (window outline) in mm."""
    s = H / SRC_HEIGHT_PX
    P = [affinity.scale(p, s * sx, s, origin=(0, 0)) for p in source_pieces_px(sliver_grow_px)]
    c = gap_close_px * s
    fills = [P[i].buffer(c, join_style=2).intersection(P[j].buffer(c, join_style=2))
             for i in range(len(P)) for j in range(i + 1, len(P))]
    S = so.unary_union(P + fills)
    pts, own = [], []
    for k, p in enumerate(P):
        ring = p.exterior
        for t in np.arange(0, ring.length, 0.02):
            q = ring.interpolate(t)
            pts.append((q.x, q.y))
            own.append(k)
    vor = so.voronoi_diagram(sg.MultiPoint(pts), envelope=S.buffer(2).envelope)
    tree = STRtree([sg.Point(p) for p in pts])
    cells = [[] for _ in P]
    for cell in vor.geoms:
        idx = tree.query(cell, predicate="contains")
        if len(idx):
            cells[own[idx[0]]].append(shapely.set_precision(cell, 1e-6))
    So = S.buffer(outer, join_style=2)
    out = []
    for k in range(len(P)):
        C = shapely.union_all(cells[k], grid_size=1e-6).buffer(0)
        q = C.buffer(-web / 2, join_style=2).intersection(So)
        if blunt > 0:
            q = q.buffer(-blunt, join_style=2).buffer(blunt, join_style=2).intersection(q)
        if q.geom_type != "Polygon":
            q = max((g for g in getattr(q, "geoms", [q]) if g.geom_type == "Polygon"),
                    key=lambda a: a.area)
        out.append(q.simplify(0.005))
    b = so.unary_union(out).bounds
    dx, dy = -(b[0] + b[2]) / 2, -(b[1] + b[3]) / 2
    return [affinity.translate(o, dx, dy) for o in out]


def metrics(pieces, stroke=0.8):
    mind = min(pieces[i].distance(pieces[j])
               for i in range(len(pieces)) for j in range(i + 1, len(pieces)))
    r = stroke / 2
    thin = [round(1 - o.buffer(-r, join_style=2).buffer(r, join_style=2)
                  .intersection(o).area / o.area, 2) for o in pieces]
    return mind, thin
