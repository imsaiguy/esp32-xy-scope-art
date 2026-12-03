"""Turn a black-ink line drawing into one continuous XY path (0..255 x 0..255) for an
oscilloscope XY display driven by two 8-bit DACs.

Pipeline: threshold -> thin to 1-px centre lines (Zhang-Suen + cleanup) -> pixel graph ->
contract to junction/endpoint graph -> make it traversable with minimal retracing
(greedy odd-node matching + Euler trail) -> link separate pieces by nearest jump ->
smooth + resample to even spacing -> write dog_path.h and a preview PNG.
"""
import heapq, math, sys
import numpy as np
from PIL import Image, ImageDraw

SRC = sys.argv[1] if len(sys.argv) > 1 else "dog.jpg"
SPACING = float(sys.argv[2]) if len(sys.argv) > 2 else 1.25   # DAC units between samples
THRESH = 140

img = np.array(Image.open(SRC).convert("L"))
ink = img < THRESH
H, W = ink.shape

# ---------------- thinning (Zhang-Suen) ----------------
def zhang_suen(b):
    b = b.copy().astype(np.uint8)
    b[0, :] = b[-1, :] = 0; b[:, 0] = b[:, -1] = 0
    changed = True
    while changed:
        changed = False
        for step in (0, 1):
            P = [None, b[:-2, 1:-1], b[:-2, 2:], b[1:-1, 2:], b[2:, 2:],
                 b[2:, 1:-1], b[2:, :-2], b[1:-1, :-2], b[:-2, :-2]]   # P2..P9 at idx1..8
            c = b[1:-1, 1:-1]
            N = sum(P[i].astype(np.int16) for i in range(1, 9))
            seq = [P[i] for i in range(1, 9)] + [P[1]]
            S = sum(((seq[i] == 0) & (seq[i + 1] == 1)).astype(np.int16) for i in range(8))
            if step == 0:
                m = (P[1] * P[3] * P[5] == 0) & (P[3] * P[5] * P[7] == 0)
            else:
                m = (P[1] * P[3] * P[7] == 0) & (P[1] * P[5] * P[7] == 0)
            rem = (c == 1) & (N >= 2) & (N <= 6) & (S == 1) & m
            if rem.any():
                b[1:-1, 1:-1][rem] = 0
                changed = True
    return b.astype(bool)

skel = zhang_suen(ink)

NB8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

def neighbours(s, y, x):
    return [(y + dy, x + dx) for dy, dx in NB8 if 0 <= y + dy < H and 0 <= x + dx < W and s[y + dy, x + dx]]

def adjacent(a, b):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1

# cleanup: remove staircase corner pixels (neighbours already connected to each other)
changed = True
while changed:
    changed = False
    for y, x in zip(*np.nonzero(skel)):
        nb = neighbours(skel, y, x)
        if len(nb) < 2:
            continue
        # neighbours must form ONE 8-connected group
        seen = {nb[0]}; stack = [nb[0]]
        while stack:
            p = stack.pop()
            for q in nb:
                if q not in seen and adjacent(p, q):
                    seen.add(q); stack.append(q)
        if len(seen) == len(nb):
            skel[y, x] = False
            changed = True

# drop tiny specks
ys, xs = np.nonzero(skel)
pix = set(zip(ys.tolist(), xs.tolist()))
nbrs = {p: [q for q in neighbours(skel, *p)] for p in pix}

# connected components of the pixel graph
comp_of = {}
comps = []
for p in pix:
    if p in comp_of: continue
    cid = len(comps); comp_of[p] = cid; stack = [p]; members = [p]
    while stack:
        u = stack.pop()
        for v in nbrs[u]:
            if v not in comp_of:
                comp_of[v] = cid; stack.append(v); members.append(v)
    comps.append(members)
comps = [c for c in comps if len(c) >= 6]          # ignore specks (<6 px)
print("skeleton px:", len(pix), " components kept:", len(comps))

def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

# ---------------- contract each component to a multigraph ----------------
class Comp:
    pass

def build(members):
    mem = set(members)
    deg = {p: len(nbrs[p]) for p in mem}
    nodes = [p for p in mem if deg[p] != 2]
    if not nodes:                                   # pure loop: pick one pixel as node
        nodes = [members[0]]
    nodeset = set(nodes)
    edges = []                                      # (u, v, [pixels u..v])
    used = set()
    for n in nodes:
        for first in nbrs[n]:
            key = (n, first)
            if key in used: continue
            path = [n, first]
            prev, cur = n, first
            while cur not in nodeset:
                nxt = [q for q in nbrs[cur] if q != prev]
                if not nxt: break
                prev, cur = cur, nxt[0]
                path.append(cur)
            used.add((path[0], path[1])); used.add((path[-1], path[-2]))
            edges.append((path[0], path[-1], path))
    # a node-to-node adjacency of two node pixels yields duplicate edge entries -> dedupe
    uniq, seen = [], set()
    for u, v, pth in edges:
        k = (min(pth[0], pth[-1]), max(pth[0], pth[-1]), len(pth), pth[1] if len(pth) > 1 else None)
        k2 = (min(u, v), max(u, v), tuple(sorted(pth)))
        if k2 in seen: continue
        seen.add(k2); uniq.append((u, v, pth))
    c = Comp(); c.nodes = nodes; c.edges = uniq
    return c

def plan_trail(c, start_hint):
    """Return pixel list covering every edge, minimal-ish retracing, starting near start_hint."""
    E = c.edges
    adj = {n: [] for n in c.nodes}
    for i, (u, v, pth) in enumerate(E):
        adj[u].append((v, i)); adj[v].append((u, i))
    deg = {n: len(adj[n]) for n in c.nodes}
    odd = [n for n in c.nodes if deg[n] % 2]
    # shortest paths between odd nodes (Dijkstra on edge length)
    def dijkstra(src):
        d = {src: 0.0}; prev = {}; pq = [(0.0, src)]
        while pq:
            du, u = heapq.heappop(pq)
            if du > d[u]: continue
            for v, i in adj[u]:
                nd = du + len(E[i][2])
                if nd < d.get(v, 1e18):
                    d[v] = nd; prev[v] = (u, i); heapq.heappush(pq, (nd, v))
        return d, prev
    dup = []                                        # extra (duplicated) edge ids
    if odd:
        info = {o: dijkstra(o) for o in odd}
        pairs = sorted(((info[a][0][b], a, b) for a in odd for b in odd if a < b))
        matched, chosen = set(), []
        for dd, a, b in pairs:
            if a in matched or b in matched: continue
            matched.update((a, b)); chosen.append((dd, a, b))
        if len(chosen) >= 1:
            # leave the most expensive pair unmatched -> open Euler trail instead of circuit
            chosen.sort()
            drop = chosen.pop()                      # farthest pair stays odd
            trail_ends = {drop[1], drop[2]}
        for dd, a, b in chosen:
            d, prev = info[a]
            cur = b
            while cur != a:
                u, i = prev[cur]; dup.append(i); cur = u
    else:
        trail_ends = set()
    # multigraph incl. duplicates
    madj = {n: [] for n in c.nodes}
    medges = []
    for i, (u, v, pth) in enumerate(E):
        medges.append((u, v, i, False))
    for i in dup:
        u, v, pth = E[i]; medges.append((u, v, i, True))
    for k, (u, v, i, d_) in enumerate(medges):
        madj[u].append((v, k)); madj[v].append((u, k))
    # start node
    cand = [n for n in c.nodes if (n in trail_ends)] if odd else list(c.nodes)
    start = min(cand, key=lambda n: dist(n, start_hint))
    # Hierholzer
    used = set(); stack = [(start, None)]; out = []
    ptr = {n: 0 for n in c.nodes}
    while stack:
        n, via = stack[-1]
        while ptr[n] < len(madj[n]) and madj[n][ptr[n]][1] in used:
            ptr[n] += 1
        if ptr[n] == len(madj[n]):
            out.append((n, via)); stack.pop()
        else:
            v, k = madj[n][ptr[n]]; used.add(k)
            stack.append((v, (k, n)))
    # popped edges, reversed, form the trail; orient each by the node we are currently at
    ekeys = [via[0] for n, via in out if via is not None]
    ekeys.reverse()
    pixels = [start]
    curn = start
    for k in ekeys:
        u, v, i, _ = medges[k]
        pth = E[i][2]
        if pth[0] == curn:
            seg, curn = pth, pth[-1]
        else:
            seg, curn = pth[::-1], pth[0]
        pixels.extend(seg[1:])
    return pixels

# Join separate pieces with SHORT bridges (minimum spanning tree over nearest pixel pairs)
# so the scope never has to make long un-blanked jumps across the picture.
if "--nobridge" not in sys.argv and len(comps) > 1:
    arrs = [np.array(c, float) for c in comps]
    in_tree = [0]
    todo = list(range(1, len(comps)))
    bridge_len = 0.0
    while todo:
        best = None
        for j in todo:
            for i in in_tree:
                d2 = ((arrs[i][:, None, :] - arrs[j][None, :, :]) ** 2).sum(-1)
                a, b = np.unravel_index(d2.argmin(), d2.shape)
                if best is None or d2[a, b] < best[0]:
                    best = (d2[a, b], i, j, a, b)
        d2, i, j, a, b = best
        pa, pb = tuple(int(v) for v in arrs[i][a]), tuple(int(v) for v in arrs[j][b])
        nbrs[pa].append(pb); nbrs[pb].append(pa)
        bridge_len += math.sqrt(d2)
        in_tree.append(j); todo.remove(j)
    print("bridges:", len(comps) - 1, " total bridge length px:", round(bridge_len))
    comps = [[p for c in comps for p in c]]

built = [build(m) for m in comps]

# ---------------- link components by nearest jump ----------------
remaining = list(range(len(built)))
# start with the component containing the topmost-left ink
cur = (0, 0)
runs = []
order_cost = 0.0
while remaining:
    best = None
    for idx in remaining:
        for n in built[idx].nodes:
            dd = dist(n, cur)
            if best is None or dd < best[0]:
                best = (dd, idx)
    dd, idx = best
    px = plan_trail(built[idx], cur)
    runs.append(px)
    remaining.remove(idx)
    cur = px[-1]
    order_cost += dd
print("runs:", len(runs), " jump px total (approx):", round(order_cost))

# ---------------- scale to DAC units, smooth, resample ----------------
allp = np.array([p for r in runs for p in r], float)
y0, y1 = allp[:, 0].min(), allp[:, 0].max()
x0, x1 = allp[:, 1].min(), allp[:, 1].max()
scale = 244.0 / max(y1 - y0, x1 - x0)
ox = 128 - (x0 + x1) / 2 * scale
oy = 128 + (y0 + y1) / 2 * scale
def to_dac(p):
    return np.array([[q[1] * scale + ox, oy - q[0] * scale] for q in p])   # flip Y

def smooth(a, k=3):
    if len(a) < 2 * k + 1: return a
    pad = np.vstack([np.repeat(a[:1], k, 0), a, np.repeat(a[-1:], k, 0)])
    ker = np.ones(2 * k + 1) / (2 * k + 1)
    out = np.column_stack([np.convolve(pad[:, j], ker, "valid") for j in range(2)])
    out[0], out[-1] = a[0], a[-1]
    return out

def resample(a, d):
    seg = np.hypot(*np.diff(a, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < d: return a[[0, -1]]
    t = np.arange(0, s[-1], d); t = np.append(t, s[-1])
    return np.column_stack([np.interp(t, s, a[:, 0]), np.interp(t, s, a[:, 1])])

pieces = [resample(smooth(to_dac(r)), SPACING) for r in runs]

JUMP_STEP = 40.0                                    # fast hop: big step => beam moves quickly
final = []
def hop(a, b):
    n = max(1, int(math.ceil(math.hypot(*(b - a)) / JUMP_STEP)))
    return [a + (b - a) * k / n for k in range(1, n)]
for i, pc in enumerate(pieces):
    if final:
        final.extend(hop(final[-1], pc[0]))
    final.extend(list(pc))
final.extend(hop(final[-1], final[0]))              # close the loop back to the start
np.save('dog_points_float.npy', np.array(final))
pts = np.clip(np.rint(np.array(final)), 0, 255).astype(np.uint8)
if len(pts) % 2:                                    # DMA wants a multiple of 4 bytes
    pts = np.vstack([pts, pts[-1:]])
print("points:", len(pts), " path length (units):", round(float(np.hypot(*np.diff(pts.astype(float), axis=0).T).sum())))


# ---- tail segmentation for animation (coordinates: DAC units, Y up) ----
PIVOT = (194.0, 94.0)                       # tail root, between back-line and rump joints
fa = np.array(final)
fx, fy = fa[:, 0], fa[:, 1]
above = fy > (104 - 1.6 * (fx - 187)) + 1.5
is_tail = ((fx > 201) & (fy > 52)) | ((fx >= 186) & (fx <= 201) & (fy >= 87) & above)
d = np.hypot(fx - PIVOT[0], fy - PIVOT[1])
w = np.clip((d - 6.0) / 22.0, 0, 1); w = w * w * (3 - 2 * w)
tail_idx = [i for i in range(len(fa)) if is_tail[i] and w[i] > 0.01]
tail_w = [int(round(w[i] * 255)) for i in tail_idx]
print("tail points:", len(tail_idx), "of", len(fa))

with open("dog_path.h", "w") as f:
    f.write("// Generated by make_path.py from %s -- do not edit.\n" % SRC)
    f.write("// Interleaved X,Y bytes: X -> DAC1 (GPIO25), Y -> DAC2 (GPIO26).\n")
    f.write("#pragma once\n#include <stdint.h>\n")
    f.write("#define DOG_POINTS %d\n" % len(pts))
    f.write("static const uint8_t dogXY[DOG_POINTS * 2] = {\n")
    flat = pts.reshape(-1)
    for i in range(0, len(flat), 24):
        f.write("  " + ",".join(str(int(v)) for v in flat[i:i + 24]) + ",\n")
    f.write("};\n")
    f.write("// Tail wag: points listed here are rotated about the pivot by (angle * weight/255).\n")
    f.write("#define DOG_TAIL_N %d\n" % len(tail_idx))
    f.write("#define DOG_PIVOT_X %.1ff\n#define DOG_PIVOT_Y %.1ff\n" % PIVOT)
    f.write("static const uint16_t dogTailIdx[DOG_TAIL_N] = {" + ",".join(map(str, tail_idx)) + "};\n")
    f.write("static const uint8_t dogTailW[DOG_TAIL_N] = {" + ",".join(map(str, tail_w)) + "};\n")

# preview: black screen, green trace, like a scope
S = 3
pv = Image.new("RGB", (256 * S, 256 * S), (0, 10, 0))
dr = ImageDraw.Draw(pv)
for i in range(len(pts) - 1):
    a, b = pts[i].astype(int), pts[i + 1].astype(int)
    jump = math.hypot(*(a - b)) > JUMP_STEP * 0.75
    dr.line([(a[0] * S, (255 - a[1]) * S), (b[0] * S, (255 - b[1]) * S)],
            fill=(120, 60, 60) if jump else (60, 255, 60), width=1)
pv.save("path_preview.png")

if "--debug" in sys.argv:
    for ri, r in enumerate(runs):
        bad = [(i, r[i], r[i+1]) for i in range(len(r)-1) if not adjacent(r[i], r[i+1])]
        print("run", ri, "len", len(r), "non-adjacent steps:", len(bad), bad[:3])
