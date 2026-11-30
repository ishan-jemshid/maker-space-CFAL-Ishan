#!/usr/bin/env python3
"""
generate_maps.py  --  PART 1: THE MAP

Writes 2D vector maps (JSON) into ./maps/.  A map is a graph of black lines on a
white floor: junctions, crossroads, bends, dead ends, loops, several routes to the
goal (small mazes).  Everything is in metres, origin bottom-left, x right, y up,
arena 12 ft x 12 ft, line 3 cm wide.

What the TESTER uses for the physics:   "segments" (polylines), "start", "finish"
What the TESTER uses only for scoring:  "nodes", "edges", "shortest_path", "checkpoints"
The BOT never sees any of it.

  start   : T-junction.  "bar" is the crossbar, "point" where the stem meets it,
            "heading_deg" the stem direction. The bot is placed on the empty side
            of the bar facing it, with every sensor on white.
  finish  : 8x8 inch black box; the goal line runs into the middle of one side.

Run:  python3 generate_maps.py [--preview]
"""
import heapq, json, math, os, random, sys

FT, IN = 0.3048, 0.0254
ARENA = 12 * FT              # 3.6576 m
MARGIN = 0.22                # line centres stay this far from the arena edge
LINE_W = 0.03                # 3 cm
BOX = 8 * IN                 # 0.2032 m
BAR_LEN = 0.30               # start crossbar (its two ends are short dead-end stubs)
MIN_SEP = 0.25               # min distance between line parts that do not share a node
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "maps")


# ------------------------------------------------------------------ graph builder
class Graph:
    def __init__(self, name, description):
        self.name, self.description = name, description
        self.nodes = {}            # id -> (x, y)
        self.edges = []            # dict(a, b, pts, length)
        self.start = None          # node id of the start T (bar centre)
        self.end = None            # node id where the line enters the finish box

    def node(self, nid, x, y):
        self.nodes[nid] = (x, y)
        return nid

    def edge(self, a, b, via=()):
        pts = [self.nodes[a]] + [tuple(p) for p in via] + [self.nodes[b]]
        L = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        self.edges.append({"a": a, "b": b, "pts": pts, "length": L})

    def arc_edge(self, a, b, bulge):
        """Edge a->b as a circular arc; bulge = sagitta (m), +ve bends left of a->b."""
        (x0, y0), (x1, y1) = self.nodes[a], self.nodes[b]
        c = math.dist((x0, y0), (x1, y1))
        if abs(bulge) < 1e-6:
            return self.edge(a, b)
        r = (c * c / 4 + bulge * bulge) / (2 * abs(bulge))
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        nx, ny = -(y1 - y0) / c, (x1 - x0) / c             # left normal
        s = 1 if bulge > 0 else -1
        cx, cy = mx + nx * s * (r - abs(bulge)) * -1, my + ny * s * (r - abs(bulge)) * -1
        a0 = math.atan2(y0 - cy, x0 - cx)
        a1 = math.atan2(y1 - cy, x1 - cx)
        d = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        n = max(4, int(abs(d) * r / 0.03))
        via = [(cx + r * math.cos(a0 + d * k / n), cy + r * math.sin(a0 + d * k / n)) for k in range(1, n)]
        self.edge(a, b, via)

    def degree(self, nid):
        return sum(1 for e in self.edges if e["a"] == nid or e["b"] == nid)

    def neighbours(self, nid):
        for e in self.edges:
            if e["a"] == nid:
                yield e["b"], e
            elif e["b"] == nid:
                yield e["a"], e

    def shortest(self, src, dst):
        dist = {src: 0.0}
        prev = {}
        pq = [(0.0, src)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist.get(u, 1e18):
                continue
            if u == dst:
                break
            for v, e in self.neighbours(u):
                nd = d + e["length"]
                if nd < dist.get(v, 1e18):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        if dst not in dist:
            return None, None
        path = [dst]
        while path[-1] != src:
            path.append(prev[path[-1]])
        return path[::-1], dist[dst]

    def all_route_lengths(self, src, dst, limit=20):
        """Lengths of all simple routes src->dst (for the description)."""
        out = []
        def dfs(u, seen, L):
            if len(out) >= limit:
                return
            if u == dst:
                out.append(L)
                return
            for v, e in self.neighbours(u):
                if v not in seen:
                    dfs(v, seen | {v}, L + e["length"])
        dfs(src, {src}, 0.0)
        return sorted(out)


# ------------------------------------------------------------------ geometry helpers
def seg_dist(p1, p2, q1, q2):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    def pt_seg(p, a, b):
        abx, aby = b[0] - a[0], b[1] - a[1]
        L2 = abx * abx + aby * aby
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / L2))
        return math.hypot(p[0] - a[0] - t * abx, p[1] - a[1] - t * aby)
    if orient(p1, p2, q1) * orient(p1, p2, q2) < 0 and orient(q1, q2, p1) * orient(q1, q2, p2) < 0:
        return 0.0
    return min(pt_seg(q1, p1, p2), pt_seg(q2, p1, p2), pt_seg(p1, q1, q2), pt_seg(p2, q1, q2))


def validate(g, bar, box_corners):
    errs = []
    lo, hi = MARGIN, ARENA - MARGIN
    pts_all = [p for e in g.edges for p in e["pts"]] + list(bar) + list(box_corners)
    for (x, y) in pts_all:
        if not (lo <= x <= hi and lo <= y <= hi):
            errs.append(f"point ({x:.2f},{y:.2f}) outside usable arena")
            break
    # non-adjacent edge parts must stay apart
    for i, e1 in enumerate(g.edges):
        for j in range(i + 1, len(g.edges)):
            e2 = g.edges[j]
            shared = {e1["a"], e1["b"]} & {e2["a"], e2["b"]}
            p, q = e1["pts"], e2["pts"]
            for s in range(len(p) - 1):
                for t in range(len(q) - 1):
                    if shared:
                        # skip the sub-segments touching the shared node
                        sn = g.nodes[next(iter(shared))]
                        if min(math.dist(p[s], sn), math.dist(p[s + 1], sn)) < 0.30 and \
                           min(math.dist(q[t], sn), math.dist(q[t + 1], sn)) < 0.30:
                            continue
                    d = seg_dist(p[s], p[s + 1], q[t], q[t + 1])
                    if d < MIN_SEP and not (shared and d < 1e-9 and
                                            (math.dist(p[s], q[t]) < 1e-9 or math.dist(p[s + 1], q[t + 1]) < 1e-9
                                             or math.dist(p[s], q[t + 1]) < 1e-9 or math.dist(p[s + 1], q[t]) < 1e-9)):
                        errs.append(f"edges {e1['a']}-{e1['b']} and {e2['a']}-{e2['b']} only {d:.2f} m apart")
                        break
                else:
                    continue
                break
    # finish box clear of everything but its own edge
    bc = [(box_corners[k], box_corners[(k + 1) % 4]) for k in range(4)]
    for e in g.edges:
        if g.end in (e["a"], e["b"]):
            continue
        for s in range(len(e["pts"]) - 1):
            if min(seg_dist(e["pts"][s], e["pts"][s + 1], a, b) for a, b in bc) < 0.18:
                errs.append(f"finish box too close to edge {e['a']}-{e['b']}")
                break
    if g.degree(g.end) != 1:
        errs.append("end node must be a dead end (degree 1)")
    if g.degree(g.start) != 1:
        errs.append("start node must have exactly the stem")
    return errs


def finalize(g, n_checkpoints=4):
    sx, sy = g.nodes[g.start]
    nb, stem = next(g.neighbours(g.start))
    p1 = stem["pts"][1] if stem["a"] == g.start else stem["pts"][-2]
    h0 = math.atan2(p1[1] - sy, p1[0] - sx)
    px, py = -math.sin(h0), math.cos(h0)
    bar = [(sx + px * BAR_LEN / 2, sy + py * BAR_LEN / 2), (sx - px * BAR_LEN / 2, sy - py * BAR_LEN / 2)]

    ex, ey = g.nodes[g.end]
    nb, last = next(g.neighbours(g.end))
    pp = last["pts"][-2] if last["b"] == g.end else last["pts"][1]
    he = math.atan2(ey - pp[1], ex - pp[0])
    cx, cy = ex + math.cos(he) * BOX / 2, ey + math.sin(he) * BOX / 2
    fx, fy, lx, ly, hb = math.cos(he), math.sin(he), -math.sin(he), math.cos(he), BOX / 2
    corners = [(cx + fx * hb + lx * hb, cy + fy * hb + ly * hb), (cx + fx * hb - lx * hb, cy + fy * hb - ly * hb),
               (cx - fx * hb - lx * hb, cy - fy * hb - ly * hb), (cx - fx * hb + lx * hb, cy - fy * hb + ly * hb)]

    errs = validate(g, bar, corners)
    sp, sl = g.shortest(g.start, g.end)
    if sp is None:
        errs.append("no route from start to end")
        sp, sl = [], 0.0
    inner = sp[1:-1]
    if inner:
        k = min(n_checkpoints, len(inner))
        idx = sorted(set(int(round((i + 1) * len(inner) / (k + 1))) - 1 for i in range(k)))
        idx = [min(max(i, 0), len(inner) - 1) for i in idx]
        checkpoints = [g.nodes[inner[i]] for i in sorted(set(idx))]
    else:
        checkpoints = []
    routes = g.all_route_lengths(g.start, g.end)
    m = {
        "name": g.name,
        "description": g.description,
        "units": "metres; origin bottom-left of arena, x right, y up",
        "arena_size_m": [round(ARENA, 4), round(ARENA, 4)],
        "line_width_m": LINE_W,
        "line_color": "black",
        "friction": 0.80,
        "friction_variation": 0.03,
        "start": {"node": g.start, "point": [round(sx, 4), round(sy, 4)], "heading_deg": round(math.degrees(h0), 2),
                  "bar": [[round(a, 4), round(b, 4)] for a, b in bar],
                  "note": "bot placed on the empty side of the bar, facing along heading_deg, all sensors on white"},
        "finish": {"node": g.end, "center": [round(cx, 4), round(cy, 4)], "size_m": round(BOX, 4),
                   "angle_deg": round(math.degrees(he), 2), "corners": [[round(a, 4), round(b, 4)] for a, b in corners]},
        "segments": [[[round(a, 4), round(b, 4)] for a, b in e["pts"]] for e in g.edges],
        "nodes": {k: [round(v[0], 4), round(v[1], 4)] for k, v in g.nodes.items()},
        "edges": [{"a": e["a"], "b": e["b"], "length": round(e["length"], 4)} for e in g.edges],
        "shortest_path": {"nodes": sp, "length": round(sl, 4)},
        "route_lengths": [round(r, 3) for r in routes],
        "checkpoints": [[round(a, 4), round(b, 4)] for a, b in checkpoints],
        "n_dead_ends": sum(1 for n in g.nodes if g.degree(n) == 1 and n not in (g.start, g.end)),
        "n_junctions": sum(1 for n in g.nodes if g.degree(n) >= 3),
    }
    return m, errs


# ------------------------------------------------------------------ hand-made maps
def grid_fn(x0, y0, step):
    return lambda i, j: (x0 + step * i, y0 + step * j)


def map_01():
    g = Graph("01_fork", "One junction: dead end to the left, goal straight on then right.")
    P = grid_fn(0.60, 0.45, 0.50)
    for (i, j) in [(3, 0), (3, 1), (1, 1), (3, 3), (5, 3), (5, 5), (1, 3)]:
        g.node(f"n{i}{j}", *P(i, j))
    g.start, g.end = "n30", "n55"
    g.edge("n30", "n31"); g.edge("n31", "n11"); g.edge("n31", "n33")
    g.edge("n33", "n13"); g.edge("n33", "n53"); g.edge("n53", "n55")
    return g


def map_02():
    g = Graph("02_crossroads", "Two crossroads with dead ends; goal needs straight, right, then a bend.")
    P = grid_fn(0.55, 0.45, 0.48)
    for (i, j) in [(3, 0), (3, 2), (1, 2), (5, 2), (3, 4), (1, 4), (5, 4), (5, 5), (3, 6), (1, 1)]:
        g.node(f"n{i}{j}", *P(i, j))
    g.start, g.end = "n30", "n55"
    g.edge("n30", "n32"); g.edge("n32", "n12"); g.edge("n12", "n11"); g.edge("n32", "n52"); g.edge("n32", "n34")
    g.edge("n34", "n14"); g.edge("n34", "n54"); g.edge("n54", "n55"); g.edge("n34", "n36")
    return g


def map_03():
    g = Graph("03_loop", "A loop: two routes to the goal, the right-hand one is shorter.")
    P = grid_fn(0.60, 0.45, 0.50)
    for (i, j) in [(3, 0), (3, 1), (1, 1), (1, 4), (3, 4), (5, 1), (5, 3), (3, 3), (3, 2), (0, 4)]:
        g.node(f"n{i}{j}", *P(i, j))
    g.start, g.end = "n30", "n32"
    g.edge("n30", "n31"); g.edge("n31", "n11"); g.edge("n11", "n14"); g.edge("n14", "n34"); g.edge("n14", "n04")
    g.edge("n34", "n33"); g.edge("n31", "n51"); g.edge("n51", "n53"); g.edge("n53", "n33"); g.edge("n33", "n32")
    return g


def map_06():
    g = Graph("06_curves_fork", "Curved lines: a loop of arcs with forks, two spurs and a straight shortcut.")
    g.node("S", 0.60, 0.45); g.node("A", 0.60, 1.30); g.node("B", 1.70, 1.70); g.node("C", 2.80, 1.30)
    g.node("D", 2.80, 2.70); g.node("E", 1.70, 3.00); g.node("F", 0.60, 2.60); g.node("G", 3.30, 1.30)
    g.node("H", 0.60, 3.10); g.node("Z", 2.80, 3.10)
    g.start, g.end = "S", "Z"
    g.edge("S", "A"); g.arc_edge("A", "B", -0.20); g.arc_edge("B", "C", -0.20); g.edge("C", "G")
    g.edge("C", "D"); g.arc_edge("D", "E", -0.08); g.arc_edge("E", "F", -0.08); g.edge("F", "A")
    g.edge("B", "E"); g.edge("F", "H"); g.edge("D", "Z")
    return g


# ------------------------------------------------------------------ random mazes
def maze(name, cols, rows, seed, extra_loops, x0, y0, step, start_col, end_cell, description):
    """Spanning-tree maze on a grid (DFS carve) plus extra loops. Start stem below row 0."""
    rnd = random.Random(seed)
    g = Graph(name, description)
    cells = {(i, j): g.node(f"c{i}_{j}", x0 + step * i, y0 + step * j) for i in range(cols) for j in range(rows)}
    g.node("S", x0 + step * start_col, y0 - step)
    g.start = "S"
    g.edge("S", cells[(start_col, 0)])
    # DFS carve
    visited = {(start_col, 0)}
    stack = [(start_col, 0)]
    carved = set()
    while stack:
        i, j = stack[-1]
        nbrs = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
                if (i + di, j + dj) in cells and (i + di, j + dj) not in visited]
        if not nbrs:
            stack.pop()
            continue
        n = rnd.choice(nbrs)
        visited.add(n)
        carved.add(frozenset(((i, j), n)))
        stack.append(n)
    # extra loops: add walls back as edges between adjacent visited cells not yet joined
    candidates = [frozenset((c, (c[0] + 1, c[1]))) for c in cells if (c[0] + 1, c[1]) in cells] + \
                 [frozenset((c, (c[0], c[1] + 1))) for c in cells if (c[0], c[1] + 1) in cells]
    candidates = [c for c in candidates if c not in carved]
    rnd.shuffle(candidates)
    for c in candidates[:extra_loops]:
        carved.add(c)
    # the end cell must be a leaf: drop every edge but the one on the shortest path to it
    for pair in carved:
        a, b = tuple(pair)
        g.edge(cells[a], cells[b])
    g.end = cells[end_cell]
    while g.degree(g.end) > 1:
        sp, _ = g.shortest(g.start, g.end)
        keep = sp[-2]
        g.edges = [e for e in g.edges if not ((e["a"] == g.end and e["b"] != keep) or (e["b"] == g.end and e["a"] != keep))]
    # remove nodes that ended up isolated
    used = {e["a"] for e in g.edges} | {e["b"] for e in g.edges}
    g.nodes = {k: v for k, v in g.nodes.items() if k in used}
    return g


def map_04():
    return maze("04_maze_5x5", 5, 5, seed=7, extra_loops=2, x0=0.80, y0=0.95, step=0.50, start_col=2,
                end_cell=(4, 4), description="5x5 maze (seed 7) with 2 loops and dead ends.")


def map_05():
    return maze("05_maze_7x7", 7, 7, seed=3, extra_loops=5, x0=0.62, y0=0.70, step=0.40, start_col=3,
                end_cell=(6, 6), description="7x7 maze (seed 3) with 5 loops - several routes of different length.")


def map_07():
    return maze("07_maze_7x7_b", 7, 7, seed=11, extra_loops=8, x0=0.62, y0=0.70, step=0.40, start_col=1,
                end_cell=(5, 6), description="7x7 maze (seed 11) with 8 loops - many alternative routes.")


MAPS = [map_01, map_02, map_03, map_04, map_05, map_06, map_07]


# ------------------------------------------------------------------ output
def preview(m, path):
    from PIL import Image, ImageDraw
    S = 220
    W = int(ARENA * S) + 1
    img = Image.new("RGB", (W, W), (255, 255, 255))
    d = ImageDraw.Draw(img)
    P = lambda p: (p[0] * S, (ARENA - p[1]) * S)
    for k in range(13):
        d.line([(k * FT * S, 0), (k * FT * S, W)], fill=(215, 215, 215))
        d.line([(0, k * FT * S), (W, k * FT * S)], fill=(215, 215, 215))
    w = max(2, int(LINE_W * S))
    for seg in m["segments"]:
        d.line([P(p) for p in seg], fill=(0, 0, 0), width=w, joint="curve")
    d.line([P(m["start"]["bar"][0]), P(m["start"]["bar"][1])], fill=(0, 0, 0), width=w)
    d.polygon([P(c) for c in m["finish"]["corners"]], fill=(0, 0, 0))
    sp = m["shortest_path"]["nodes"]
    for a, b in zip(sp, sp[1:]):
        d.line([P(m["nodes"][a]), P(m["nodes"][b])], fill=(90, 200, 90), width=3)
    for c in m["checkpoints"]:
        x, y = P(c)
        d.ellipse([x - 7, y - 7, x + 7, y + 7], outline=(0, 120, 255), width=3)
    d.text(P(m["start"]["point"]), " START", fill=(255, 0, 0))
    d.text(P(m["finish"]["center"]), " FINISH", fill=(255, 0, 0))
    img.save(path)


def main():
    os.makedirs(OUT, exist_ok=True)
    ok = True
    for fn in MAPS:
        g = fn()
        m, errs = finalize(g)
        if errs:
            ok = False
            print(f"[INVALID] {m['name']}")
            for e in errs[:12]:
                print("    -", e)
        else:
            print(f"[ok] {m['name']:<16s} shortest {m['shortest_path']['length']:.2f} m of routes "
                  f"{m['route_lengths'][:5]}  junctions {m['n_junctions']}  dead ends {m['n_dead_ends']}  "
                  f"checkpoints {len(m['checkpoints'])}")
        with open(os.path.join(OUT, m["name"] + ".json"), "w") as f:
            json.dump(m, f, indent=1)
        if "--preview" in sys.argv:
            preview(m, os.path.join(OUT, "preview_" + m["name"] + ".png"))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
