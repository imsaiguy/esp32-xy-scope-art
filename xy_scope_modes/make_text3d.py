"""Build a 3D wireframe of block text for the oscilloscope XY display.

Each letter is a stroke-font polyline set on a 4 x 6 grid. Every stroke is drawn on a front
face (z=+D) and a back face (z=-D), joined by rungs at each vertex (extrusion). Neighbouring
letters are bridged. Because the scope cannot blank the beam, the whole wireframe is walked as
ONE closed continuous path (Euler circuit after duplicating the cheapest edges to fix odd
vertices). Writes text3d_data.h (vertex table + walk) and text3d_preview.png.
"""
import heapq, math, sys
import numpy as np
from PIL import Image, ImageDraw

TEXT = sys.argv[1] if len(sys.argv) > 1 else "IMSAIDOG"
DEPTH = 2.0          # half thickness (world units)
YS = 1.45            # vertical stretch of the glyphs (taller letters read better on a scope)
ADV = 5.5            # letter advance (letter width 4 + gap 1.5)

FONT = {
    "I": [[(1, 6), (2, 6), (3, 6)], [(2, 6), (2, 0)], [(1, 0), (2, 0), (3, 0)]],
    "M": [[(0, 0), (0, 6), (2, 3), (4, 6), (4, 0)]],
    "S": [[(4, 5), (3, 6), (1, 6), (0, 5), (0, 4), (1, 3), (3, 3), (4, 2), (4, 1), (3, 0), (1, 0), (0, 1)]],
    "A": [[(0, 0), (2 / 3, 2), (2, 6), (10 / 3, 2), (4, 0)], [(2 / 3, 2), (10 / 3, 2)]],
    "D": [[(0, 0), (0, 6), (2.5, 6), (4, 4.5), (4, 1.5), (2.5, 0), (0, 0)]],
    "O": [[(1, 0), (3, 0), (4, 1.5), (4, 4.5), (3, 6), (1, 6), (0, 4.5), (0, 1.5), (1, 0)]],
    "G": [[(4, 5), (3, 6), (1, 6), (0, 4.5), (0, 1.5), (1, 0), (3, 0), (4, 1), (4, 3), (2.2, 3)]],
}

# ---- build vertices / edges ----------------------------------------------------
n = len(TEXT)
total_w = n * 4 + (n - 1) * 1.5
cx, cy = total_w / 2, 3.0
verts = []            # (x, y) per base vertex
vkey = {}
letter_verts = []     # base-vertex ids per letter
edges2d = set()       # base polyline edges
for li, ch in enumerate(TEXT):
    ox = li * ADV
    ids = []
    for poly in FONT[ch]:
        prev = None
        for (px, py) in poly:
            k = (li, round(px, 3), round(py, 3))
            if k not in vkey:
                vkey[k] = len(verts); verts.append((ox + px - cx, (py - cy) * YS))
            vid = vkey[k]
            if vid not in ids: ids.append(vid)
            if prev is not None and prev != vid:
                edges2d.add((min(prev, vid), max(prev, vid)))
            prev = vid
    letter_verts.append(ids)

# bridge each pair of neighbouring letters at their nearest vertices
bridges = []
for li in range(n - 1):
    best = None
    for a in letter_verts[li]:
        for b in letter_verts[li + 1]:
            d = math.dist(verts[a], verts[b])
            if best is None or d < best[0]: best = (d, a, b)
    bridges.append((best[1], best[2]))
    edges2d.add((min(best[1], best[2]), max(best[1], best[2])))

NV = len(verts) * 2          # node 2v = front, 2v+1 = back
pos = []
for (x, y) in verts:
    pos.append((x, y, DEPTH)); pos.append((x, y, -DEPTH))

edges = []
for (a, b) in sorted(edges2d):
    edges.append((2 * a, 2 * b)); edges.append((2 * a + 1, 2 * b + 1))
for v in range(len(verts)):
    edges.append((2 * v, 2 * v + 1))                     # rungs
def length(e): return math.dist(pos[e[0]], pos[e[1]])
print("vertices:", NV, " edges:", len(edges), " letters:", n)

# ---- Euler circuit with duplicated shortest paths between odd vertices --------
adj = {i: [] for i in range(NV)}
for k, (a, b) in enumerate(edges):
    adj[a].append((b, k)); adj[b].append((a, k))
odd = [v for v in adj if len(adj[v]) % 2]

def dijkstra(src):
    d = {src: 0.0}; prev = {}; pq = [(0.0, src)]
    while pq:
        du, u = heapq.heappop(pq)
        if du > d[u]: continue
        for v, k in adj[u]:
            nd = du + length(edges[k])
            if nd < d.get(v, 1e18):
                d[v] = nd; prev[v] = (u, k); heapq.heappush(pq, (nd, v))
    return d, prev

info = {o: dijkstra(o) for o in odd}
pairs = sorted((info[a][0][b], a, b) for a in odd for b in odd if a < b)
matched = set(); dup = []
for dd, a, b in pairs:
    if a in matched or b in matched: continue
    matched.update((a, b))
    cur = b
    while cur != a:
        u, k = info[a][1][cur]; dup.append(k); cur = u
medges = [(a, b) for (a, b) in edges] + [edges[k] for k in dup]
madj = {i: [] for i in range(NV)}
for k, (a, b) in enumerate(medges):
    madj[a].append((b, k)); madj[b].append((a, k))
assert all(len(madj[v]) % 2 == 0 for v in madj), "odd vertex remained"

start = 0
used = set(); ptr = {i: 0 for i in range(NV)}
stack = [start]; walk = []
while stack:
    v = stack[-1]
    while ptr[v] < len(madj[v]) and madj[v][ptr[v]][1] in used:
        ptr[v] += 1
    if ptr[v] == len(madj[v]):
        walk.append(v); stack.pop()
    else:
        w, k = madj[v][ptr[v]]; used.add(k); stack.append(w)
walk.reverse()
assert walk[0] == walk[-1] and len(walk) == len(medges) + 1
base_len = sum(length(e) for e in edges); walk_len = sum(math.dist(pos[a], pos[b]) for a, b in zip(walk, walk[1:]))
print("walk edges:", len(walk) - 1, " world length: %.0f (wireframe %.0f, retrace x%.2f)" % (walk_len, base_len, walk_len / base_len))

# ---- header ---------------------------------------------------------------------
with open("text3d_data.h", "w") as f:
    f.write('// Generated by make_text3d.py for "%s" -- do not edit.\n#pragma once\n#include <stdint.h>\n' % TEXT)
    f.write("#define T3_NV %d\n#define T3_NW %d\n" % (NV, len(walk)))
    f.write("static const float t3V[T3_NV][3] = {\n")
    for (x, y, z) in pos: f.write("  {%.3ff, %.3ff, %.3ff},\n" % (x, y, z))
    f.write("};\nstatic const uint8_t t3Walk[T3_NW] = {" + ",".join(map(str, walk)) + "};\n")

# ---- preview using the same projection as the firmware ---------------------------
def project(psi, tilt, bob, S=5.3, Dc=130.0):
    out = []
    cp, sp, ct, st = math.cos(psi), math.sin(psi), math.cos(tilt), math.sin(tilt)
    for (x, y, z) in pos:
        x1 = x * cp + z * sp; z1 = -x * sp + z * cp          # spin about Y
        y2 = y * ct - z1 * st; z2 = y * st + z1 * ct         # tilt about X
        k = Dc / (Dc - z2)
        out.append((128 + S * x1 * k, 128 + S * y2 * k + bob))
    return out

mx = 0
for deg in range(0, 360, 5):
    for tilt in (-0.25, 0.25):
        for bob in (-8, 8):
            p = project(math.radians(deg), tilt, bob)
            mx = max(mx, max(abs(a - 128) for q in p for a in q))
print("max excursion from centre (DAC units, limit 127): %.1f" % mx)

sheet = Image.new("RGB", (4 * 256, 256), (0, 10, 0))
for fi, deg in enumerate((0, 25, 50, 75)):
    p = project(math.radians(deg), 0.15, 0)
    dr = ImageDraw.Draw(sheet)
    for a, b in zip(walk, walk[1:]):
        dr.line([(fi * 256 + p[a][0], 255 - p[a][1]), (fi * 256 + p[b][0], 255 - p[b][1])], fill=(60, 255, 60))
sheet.save("text3d_preview.png")
