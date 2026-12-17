"""Build a body model's mesh data and embed it in index.html (one entry of the page's model switch).

    python tools/build_mesh.py --fbx CK_Torso_Clothed.fbx --id clothed --label 谷間なし
    python tools/build_mesh.py --fbx CK_Torso_Fold_Inner_Rounded.fbx --id cleavage --label 谷間あり --side-reach 0.015
    options: [--html index.html] [--blender <blender.exe>] [--faces 14000] [--out <file>]

Needs numpy and Blender (QuadriFlow remesh; found under "C:/Program Files/Blender Foundation", on PATH, or from
the BLENDER environment variable). Each model is one MODELS.push({...}) block between "BEGIN MESH DATA <id>" and
"END MESH DATA <id>" markers in index.html: the block of the same id is replaced, a new id is added at the end
(before "END MODELS"; the switch lists the models in that order, the first is the default). A block holds

  meta / b64   the remeshed body: positions, per-vertex masks (how much each side's breast field moves the vertex,
               breast core for the wireframe colour, cut faces), ambient occlusion, triangles
  shape        breast centroid and extents, chest-wall / front depth, volume (physics reference and size)
  vol          quadrature of the breast volume (the per-frame volume correction)

The constants below fit this model (axes, the heights of the chest-wall sections, the fades of the masks).
A different model needs them checked, with the masks looked at in the page's "重ね表示" view.
"""
import argparse
import base64
import glob
import heapq
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fbx_binary import read_mesh  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# file axes → torso-local (x right, y up, z forward, m): the model faces −X with Z up in the file
Y0 = 0.24                    # height of the bust centre in the file (becomes y = 0)
def to_local(V):
    return np.stack([-V[:, 1], V[:, 2] - Y0, -V[:, 0]], 1).astype(np.float64)

# chest wall (the torso without the breasts): interpolated between the body's cross-sections just below the
# breasts (YL) and above them (YU), in polar coordinates around the vertical line (x = 0, z = ZC)
ZC, YL, YU = -0.02, -0.12, 0.16
SHARP_DEG = 45               # normals are split across edges sharper than this (cut faces at neck and waist)
MERGE_EDGE = 0.003           # remesh clean-up: clusters joined by shorter edges are merged (m)
AO_DIRS, AO_RES = 96, 0.003  # ambient occlusion: directions, depth-map resolution (m)
VOL_CELL, VOL_COARSE = 0.016, 0.027   # breast volume: sampling cell, merged quadrature cell (m)
DATA_BEGIN = '// ---- BEGIN MESH DATA {} '
DATA_END = '// ---- END MESH DATA {} ----'
MODELS_END = '// ---- END MODELS ----'


def ss(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def find_blender(arg):
    if arg: return arg
    if os.environ.get('BLENDER'): return os.environ['BLENDER']
    found = sorted(glob.glob('C:/Program Files/Blender Foundation/Blender */blender.exe'),
                   key=lambda p: [int(v) for v in re.findall(r'\d+', os.path.basename(os.path.dirname(p)))])
    if found: return found[-1]
    path = shutil.which('blender')
    if path: return path
    raise SystemExit('Blender not found: pass --blender <path> or set BLENDER')


def remesh(V, polys, blender, faces, work):
    src, dst = os.path.join(work, 'dense.npz'), os.path.join(work, 'remesh.npz')
    np.savez(src, V=V, P=np.concatenate(polys).astype(np.int32), S=np.array([len(p) for p in polys], np.int32))
    r = subprocess.run([blender, '-b', '--factory-startup', '--python', os.path.join(HERE, 'blender_remesh.py'),
                        '--', src, dst, str(faces)], capture_output=True, text=True)
    if r.returncode != 0 or not os.path.exists(dst):
        sys.stderr.write(r.stdout[-3000:] + r.stderr[-3000:])
        raise SystemExit('Blender remesh failed')
    d = np.load(dst)
    return d['V'], d['T']


def _merge(L, T, pairs):
    """Merge the vertices joined by `pairs` (to their mean) and drop the triangles that collapse."""
    par = np.arange(len(L))
    def fd(i):
        while par[i] != i:
            par[i] = par[par[i]]; i = par[i]
        return i
    for i, j in pairs:
        ri, rj = fd(i), fd(j)
        if ri != rj: par[rj] = ri
    root = np.array([fd(i) for i in range(len(L))])
    u, inv = np.unique(root, return_inverse=True)
    Ln = np.zeros((len(u), 3)); cnt = np.zeros(len(u))
    np.add.at(Ln, inv, L); np.add.at(cnt, inv, 1); L = Ln / cnt[:, None]
    T = inv[T]; T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 2] != T[:, 0])]
    _, ui = np.unique(np.sort(T, 1), axis=0, return_index=True)
    return L, T[np.sort(ui)]


def _edges(L, T):
    a, b, c = L[T[:, 0]], L[T[:, 1]], L[T[:, 2]]
    fn = np.cross(b - a, c - a); fnu = fn / np.linalg.norm(fn, axis=1)[:, None]
    Ed = {}
    for f, t in enumerate(T):
        for k in range(3): Ed.setdefault(tuple(sorted((t[k], t[(k + 1) % 3]))), []).append(f)
    folded = [fs for fs in Ed.values() if len(fs) == 2 and np.dot(fnu[fs[0]], fnu[fs[1]]) < -0.2]
    return Ed, folded, np.linalg.norm(fn, axis=1) / 2


def dense_faces(DL, polys):
    """Centres and unit normals of the dense mesh's polygons (Newell normal)."""
    nrm, cen = [], []
    for p in polys:
        Pp = DL[p]
        n = 0.5 * np.sum(np.cross(Pp, np.roll(Pp, -1, 0)), 0)
        nrm.append(n / (np.linalg.norm(n) + 1e-30)); cen.append(Pp.mean(0))
    return np.array(cen), np.array(nrm)


def clean(L, T, dense):
    """Orient outward and remove what QuadriFlow sometimes leaves: tiny tangles, folds the source mesh does not
    have (a deep crease of the model, e.g. a cleavage, is kept), stray vertices."""
    dcen, dnrm = dense
    def real_crease(p):
        N = dnrm[np.linalg.norm(dcen - p, axis=1) < 0.008]
        return len(N) > 1 and (N @ N.T).min() < -0.2
    a, b, c = L[T[:, 0]], L[T[:, 1]], L[T[:, 2]]
    out = np.sum(np.cross(b - a, c - a) * ((a + b + c) / 3 - [0, 0.03, 0.0]), 1)
    if (out > 0).mean() < 0.5: T = T[:, [0, 2, 1]]
    for _ in range(3):                       # clusters joined by very short edges
        Ed = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
        short = Ed[np.linalg.norm(L[Ed[:, 0]] - L[Ed[:, 1]], axis=1) < MERGE_EDGE]
        if len(short) == 0: break
        L, T = _merge(L, T, short)
    for _ in range(6):                       # folds: collapse the shortest edge of the smaller triangle
        _, folded, area = _edges(L, T)
        pairs = []
        for fs in folded:
            if real_crease(L[T[fs[0]]].mean(0)): continue
            f = min(fs, key=lambda f: area[f])
            t = T[f]; e = [(t[k], t[(k + 1) % 3]) for k in range(3)]
            pairs.append(min(e, key=lambda ij: np.linalg.norm(L[ij[0]] - L[ij[1]])))
        if not pairs: break
        L, T = _merge(L, T, pairs)
    used = np.zeros(len(L), bool); used[T.ravel()] = True   # vertices no triangle uses
    if not used.all():
        L = L[used]; T = (np.cumsum(used) - 1)[T]
    Ed, folded, _ = _edges(L, T)
    nonman = sum(1 for fs in Ed.values() if len(fs) != 2)
    print(f'mesh: {len(L)} vertices, {len(T)} triangles, non-manifold edges {nonman}, folded edges {len(folded)}'
          + (' (deep creases of the model)' if folded and not nonman else ''))
    if nonman: print('  warning: the remesh is not manifold; check the page for shading artefacts')
    return L, T


def split_sharp(L, T):
    """Per-vertex normals, with vertices split across sharp edges. Returns positions, normals, triangles and the
    unsplit vertex of each new vertex."""
    a, b, c = L[T[:, 0]], L[T[:, 1]], L[T[:, 2]]
    fn = np.cross(b - a, c - a); fnu = fn / np.linalg.norm(fn, axis=1)[:, None]
    inc = [[] for _ in range(len(L))]
    for f, tri in enumerate(T):
        for v in tri: inc[v].append(f)
    cos_t = np.cos(np.radians(SHARP_DEG))
    P, N, orig, Tn = [], [], [], np.zeros_like(T)
    for v in range(len(L)):
        groups = []
        for f in inc[v]:
            for g in groups:
                if np.dot(fnu[f], fnu[g[0]]) > cos_t: g.append(f); break
            else: groups.append([f])
        for g in groups:
            n = np.sum(fn[g], 0); n /= np.linalg.norm(n)
            idx = len(P); P.append(L[v]); N.append(n); orig.append(v)
            for f in g: Tn[f, list(T[f]).index(v)] = idx
    return np.array(P), np.array(N), Tn, np.array(orig)


def wall_model(DL):
    """Chest wall radius r(θ, y) around (x = 0, z = ZC) from the dense mesh's sections at YL and YU."""
    bins = np.radians(np.arange(-180, 181, 3))
    def section(y0):
        S = DL[np.abs(DL[:, 1] - y0) < 0.003]
        th = np.arctan2(S[:, 0], S[:, 2] - ZC); r = np.hypot(S[:, 0], S[:, 2] - ZC)
        out = []
        for t in bins:
            mm = np.abs(np.angle(np.exp(1j * (th - t)))) < np.radians(2.5)
            out.append(r[mm].max() if mm.any() else np.nan)
        out = np.array(out); ok = ~np.isnan(out)
        return np.interp(bins, bins[ok], out[ok])
    rL, rU = section(YL), section(YU)
    def rwall(x, y, z):
        th = np.arctan2(x, z - ZC); t = np.clip((y - YL) / (YU - YL), 0, 1)
        a = np.interp(th, bins, rL); u = np.interp(th, bins, rU)
        side = ss(np.radians(35), np.radians(65), np.abs(th))   # sides: the ribcage widens only a little toward the armpit
        return a + t * ((u - a) * (1 - side) + 0.02 * side)
    return rwall


def arm_cap_plane(dense):
    """Plane of the arm-hole cut face (+x side) from the dense mesh: unit normal and distance."""
    cen, nrm = dense
    cm = (cen[:, 0] > 0.18) & (nrm[:, 0] > 0.97)
    cn = nrm[cm].mean(0); cn /= np.linalg.norm(cn)
    return cn, float(np.median(cen[cm] @ cn))


def masks(L, T0, P, N, orig, rwall, cn, cd, reach):
    """Breast core (protrudes from the chest wall) and the faded per-side masks, on the unsplit mesh."""
    rho = np.hypot(P[:, 0], P[:, 2] - ZC) - rwall(P[:, 0], P[:, 1], P[:, 2])
    inY = (P[:, 1] > YL - 0.005) & (P[:, 1] < YU + 0.005)
    Pm = np.abs(P[:, [0]]) * [1, 0, 0] + P * [0, 1, 1]
    Nm = N * np.where(P[:, [0]] < 0, [-1, 1, 1], [1, 1, 1])
    armcap = (np.abs(Pm @ cn - cd) < 0.002) & (Nm @ cn > 0.97)
    endcap = (np.abs(N[:, 1]) > 0.97) & ((P[:, 1] < L[:, 1].min() + 0.004) | (P[:, 1] > L[:, 1].max() - 0.004))
    cap = armcap | endcap
    core = (ss(0.004, 0.02, rho) * inY * (~cap) * ss(-0.05, 0.0, P[:, 2])
            * (1 - ss(0.06, 0.10, P[:, 1]) * ss(0.17, 0.20, np.abs(P[:, 0]))))      # not the armpit
    n0 = len(L)
    core0 = np.zeros(n0); np.maximum.at(core0, orig, core)
    E = np.unique(np.sort(np.concatenate([T0[:, [0, 1]], T0[:, [1, 2]], T0[:, [2, 0]]]), 1), axis=0)
    nb = [[] for _ in range(n0)]
    for i, j in E:
        l = np.linalg.norm(L[i] - L[j]); nb[i].append((j, l)); nb[j].append((i, l))
    for _ in range(2):                       # fill isolated holes (a vertex whose neighbours are mostly core)
        c2 = core0.copy()
        for i in range(n0):
            if core0[i] < 0.5:
                nv = np.array([core0[j] for j, _ in nb[i]])
                if (nv > 0.5).mean() > 0.6: c2[i] = nv.mean()
        core0 = c2
    dist = np.full(n0, np.inf); h = []       # geodesic distance from the core
    for i in np.where(core0 >= 0.5)[0]: dist[i] = 0; h.append((0.0, i))
    heapq.heapify(h)
    while h:
        dd, i = heapq.heappop(h)
        if dd > dist[i]: continue
        for j, l in nb[i]:
            if dd + l < dist[j]: dist[j] = dd + l; heapq.heappush(h, (dd + l, j))
    # fade: wide over the upper slope, narrow below the fold (the belly stays put), medium elsewhere
    y = L[:, 1]
    B = 0.045 + 0.03 * ss(0.0, 0.12, y) - 0.025 * (1 - ss(-0.16, -0.12, y))
    fade = 1 - ss(0, 1, dist / B)
    m = np.where(core0 >= 0.5, np.maximum(core0, fade), fade)
    for _ in range(6):                       # smooth (the full core stays at 1)
        m2 = m.copy()
        for i in range(n0): m2[i] = 0.5 * m[i] + 0.5 * np.mean([m[j] for j, _ in nb[i]])
        m = np.maximum(m2, (core0 >= 0.9) * 1.0)
    # per side: each side's field reaches `reach` past the midline. A bridged bust (clothed, no cleavage) moves the
    # bridge with both sides (0.08); separate breasts split at the midline, the cleavage follows both a little
    x = L[:, 0]
    if reach > 0.03:
        mS = np.stack([m * ss(-reach, 0.0, -x), m * ss(-reach, 0.0, x)], 1)   # side 0 (s = −1), side 1 (s = +1)
    else:
        mS = np.stack([m * ss(-reach, reach, -x), m * ss(-reach, reach, x)], 1)
    print(f'masks: {(m > 0.01).sum()} moving vertices, {(core0 > 0.5).sum()} in the breast core')
    return mS, core0, cap


def ambient_occlusion(L, T0, P, N):
    rng = np.random.default_rng(3)
    dirs = rng.normal(size=(AO_DIRS, 3)); dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
    num, den = np.zeros(len(P)), np.zeros(len(P))
    K = 6; bary = [(1 - i / K - j / K, i / K, j / K) for i in range(K + 1) for j in range(K + 1 - i)]
    for d in dirs:                           # orthographic depth map along d; a vertex sees d if nothing is in front
        up = np.array([0, 1, 0]) if abs(d[1]) < 0.9 else np.array([1, 0, 0])
        u = np.cross(up, d); u /= np.linalg.norm(u); v = np.cross(d, u)
        Q = np.stack([L @ u, L @ v, L @ d], 1)
        u0, v0 = Q[:, 0].min() - 0.01, Q[:, 1].min() - 0.01
        W = int((Q[:, 0].max() - u0) / AO_RES) + 4; H = int((Q[:, 1].max() - v0) / AO_RES) + 4
        zb = np.full((H, W), -1e9)
        for w0, w1, w2 in bary:
            p = w0 * Q[T0[:, 0]] + w1 * Q[T0[:, 1]] + w2 * Q[T0[:, 2]]
            np.maximum.at(zb, (((p[:, 1] - v0) / AO_RES).astype(int), ((p[:, 0] - u0) / AO_RES).astype(int)), p[:, 2])
        q = np.stack([P @ u, P @ v, P @ d], 1)
        x = ((q[:, 0] - u0) / AO_RES).astype(int); y = ((q[:, 1] - v0) / AO_RES).astype(int)
        wgt = np.maximum(N @ d, 0)
        tanA = np.sqrt(np.maximum(1 - wgt ** 2, 0)) / np.maximum(wgt, 0.08)     # slope-scaled bias
        vis = q[:, 2] >= zb[np.clip(y, 0, H - 1), np.clip(x, 0, W - 1)] - (0.004 + 1.5 * AO_RES * tanA)
        num += wgt * vis; den += wgt
    return num / np.maximum(den, 1e-6)


def breast_volume(L, T0, rwall):
    """Sample the breast (inside the body, outside the chest wall, +x side) on a grid; shape reference values."""
    A, Bv, C = L[T0[:, 0]], L[T0[:, 1]], L[T0[:, 2]]
    def zcross(x, y):                        # crossings of the line (x, y, ·) with the mesh, sorted
        a, bb, cc = A[:, :2], Bv[:, :2], C[:, :2]
        d = (bb[:, 1] - cc[:, 1]) * (a[:, 0] - cc[:, 0]) + (cc[:, 0] - bb[:, 0]) * (a[:, 1] - cc[:, 1])
        with np.errstate(divide='ignore', invalid='ignore'):
            l1 = ((bb[:, 1] - cc[:, 1]) * (x - cc[:, 0]) + (cc[:, 0] - bb[:, 0]) * (y - cc[:, 1])) / d
            l2 = ((cc[:, 1] - a[:, 1]) * (x - cc[:, 0]) + (a[:, 0] - cc[:, 0]) * (y - cc[:, 1])) / d
            l3 = 1 - l1 - l2
            m = (l1 >= 0) & (l2 >= 0) & (l3 >= 0) & (np.abs(d) > 1e-14)
        return np.sort(l1[m] * A[m, 2] + l2[m] * Bv[m, 2] + l3[m] * C[m, 2])
    h, pts = VOL_CELL, []
    for x in np.arange(h / 2, 0.26, h):
        for y in np.arange(YL + h / 2, YU, h):
            zc = zcross(x + 1e-5, y + 1e-5)
            if len(zc) < 2: continue
            for z in np.arange(-0.05 + h / 2, 0.26, h):
                if np.sum(zc > z) % 2 == 0: continue                   # outside the body
                if np.hypot(x, z - ZC) <= rwall(x, y, z): continue     # inside the chest wall
                if y > 0.06 and x > 0.17: continue                     # armpit
                pts.append((x, y, z))
    pts = np.array(pts); w = h ** 3
    E = pts.mean(0)
    z = E[2]
    for _ in range(60):                      # chest wall on the line through the centroid
        z -= 0.8 * (np.hypot(E[0], z - ZC) - rwall(E[0], E[1], z))
    shape = dict(E=[round(float(v), 4) for v in E],
                 rP=[round(float(v), 4) for v in np.maximum((pts - E).max(0) + h / 2, 0.02)],
                 rN=[round(float(v), 4) for v in np.maximum((E - pts).max(0) + h / 2, 0.02)],
                 wallZ=round(float(z), 4), frontZ=round(float(zcross(E[0], E[1]).max()), 4),
                 vol=round(len(pts) * w * 1e6))
    # quadrature: fine cells merged into coarse ones (weight = their volume, at their centroid)
    key = np.floor(pts / VOL_COARSE).astype(int); uk, inv = np.unique(key, axis=0, return_inverse=True)
    qc = np.zeros((len(uk), 3)); qn = np.zeros(len(uk))
    np.add.at(qc, inv, pts); np.add.at(qn, inv, 1); qc /= qn[:, None]
    quad = np.concatenate([np.round(qc * 1e4), np.round(qn[:, None] * w * 1e9)], 1).astype(int).flatten().tolist()
    print(f'breast: {shape["vol"]} cm³ per side, centroid {shape["E"]}, chest wall z {shape["wallZ"]}, '
          f'front z {shape["frontZ"]}, {len(qc)} quadrature points')
    return shape, quad


def cut_faces(P, N, T, cap, cn):
    """Cut faces (arm holes, neck, waist): the caps grown over the flat part of the arm holes, small islands dropped."""
    Nm = N * np.where(P[:, [0]] < 0, [-1, 1, 1], [1, 1, 1])
    cand = ((Nm @ cn > 0.985) & (np.abs(P[:, 0]) > 0.2)) | cap
    adj = [[] for _ in range(len(P))]
    for t in T:
        for k in range(3): adj[t[k]] += [t[(k + 1) % 3], t[(k + 2) % 3]]
    cut = np.zeros(len(P), bool); cut[cap] = True
    st = list(np.where(cap)[0])
    while st:
        i = st.pop()
        for j in adj[i]:
            if cand[j] and not cut[j]: cut[j] = True; st.append(j)
    lab = np.full(len(P), -1)
    for i in np.where(cut)[0]:
        if lab[i] >= 0: continue
        comp, st = [i], [i]; lab[i] = i
        while st:
            k = st.pop()
            for j in adj[k]:
                if cut[j] and lab[j] < 0: lab[j] = i; st.append(j); comp.append(j)
        if len(comp) < 30: cut[comp] = False
    return cut


def data_block(P, T, mS, core, cut, ao, cn, shape, quad, fbx, mid, label):
    name = os.path.splitext(fbx)[0]
    lo = P.min(0); sc = (P.max(0) - lo) / 65535
    qp = np.round((P - lo) / sc).astype(np.uint16)
    mb = np.round(np.clip(np.concatenate([mS, core[:, None], cut[:, None] * 1.0], 1), 0, 1) * 255).astype(np.uint8)
    ab = np.round(np.clip(ao, 0, 1) * 255).astype(np.uint8)
    buf = qp.tobytes() + mb.tobytes() + ab.tobytes() + b'\x00' * ((len(P) * 11) % 2) + T.astype(np.uint16).tobytes()
    meta = dict(nV=int(len(P)), nT=int(len(T)), lo=[round(float(v), 6) for v in lo], sc=[float(v) for v in sc],
                capN=[round(float(v), 4) for v in cn])
    js = lambda v: json.dumps(v, ensure_ascii=False)
    return (f'{DATA_BEGIN.format(mid)}: generated by tools/build_mesh.py from {fbx} (do not edit by hand) ----\n'
            f'// meta / b64: {len(P)} vertices / {len(T)} triangles: positions (uint16, quantised), mask (uint8 ×4: side 0, '
            'side 1, breast core, cut face), AO (uint8), indices (uint16); capN: normal of the arm-hole cut face (+x side)\n'
            '// vol: breast volume quadrature (x ≥ 0 side): x, y, z (0.1 mm), weight (mm³) per point\n'
            f'MODELS.push({{ id: {js(mid)}, label: {js(label)}, name: {js(name)}, meta: {js(meta)},\n'
            f'  shape: {js(shape)},\n'
            f'  vol: {json.dumps(quad).replace(" ", "")},\n'
            f"  b64: '{base64.b64encode(buf).decode()}' }});\n"
            f'{DATA_END.format(mid)}\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--fbx', default=os.path.join(ROOT, 'CK_Torso_Clothed.fbx'))
    ap.add_argument('--id', help='model id in the page (default: from the file name)')
    ap.add_argument('--label', help='button label of the model switch (default: the file name)')
    ap.add_argument('--html', default=os.path.join(ROOT, 'index.html'))
    ap.add_argument('--blender')
    ap.add_argument('--faces', type=int, default=14000, help='QuadriFlow target quad count (≈ vertices)')
    ap.add_argument('--side-reach', type=float, default=0.08,
                    help='how far each side moves past the midline (m): 0.08 for a bridged bust, ~0.015 with cleavage')
    ap.add_argument('--out', help='write the data block to this file instead of updating the HTML')
    args = ap.parse_args()

    V, polys = read_mesh(args.fbx)
    print(f'{os.path.basename(args.fbx)}: {len(V)} vertices, {len(polys)} polygons')
    DL = to_local(V)
    with tempfile.TemporaryDirectory() as work:
        RV, RT = remesh(V, polys, find_blender(args.blender), args.faces, work)
    dense = dense_faces(DL, polys)
    L, T0 = clean(to_local(RV), RT, dense)
    P, N, T, orig = split_sharp(L, T0)
    rwall = wall_model(DL)
    cn, cd = arm_cap_plane(dense)
    mS, core0, cap = masks(L, T0, P, N, orig, rwall, cn, cd, args.side_reach)
    ao = ambient_occlusion(L, T0, P, N)
    shape, quad = breast_volume(L, T0, rwall)
    cut = cut_faces(P, N, T, cap, cn)
    fbx = os.path.basename(args.fbx)
    mid = args.id or re.sub(r'[^a-z0-9]+', '-', os.path.splitext(fbx)[0].lower()).strip('-')
    block = data_block(P, T, mS[orig], core0[orig], cut, ao, cn, shape, quad, fbx, mid,
                       args.label or os.path.splitext(fbx)[0])
    if args.out:
        open(args.out, 'w', encoding='utf-8', newline='\n').write(block)
        print('wrote', args.out); return
    html = open(args.html, encoding='utf-8').read()
    i, j = html.find(DATA_BEGIN.format(mid)), html.find(DATA_END.format(mid))
    if i >= 0 and j >= 0:
        j = html.index('\n', j) + 1; what = 'replaced'
    else:
        i = j = html.find(MODELS_END); what = 'added'
        if i < 0: raise SystemExit(f'{args.html}: "{MODELS_END}" marker not found')
    open(args.html, 'w', encoding='utf-8', newline='\n').write(html[:i] + block + html[j:])
    print(f'{args.html}: {what} model "{mid}" ({len(block) // 1024} KB of mesh data)')


if __name__ == '__main__':
    main()
