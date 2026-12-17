"""Minimal reader for binary FBX files (7.x): the vertices and polygons of the first mesh geometry.

Only what tools/build_mesh.py needs; no materials, skinning or blend shapes. Requires numpy.
"""
import struct
import zlib

import numpy as np


def read_nodes(path):
    data = open(path, 'rb').read()
    if not data.startswith(b'Kaydara FBX Binary'):
        raise ValueError(f'{path}: not a binary FBX file (export it as binary FBX)')
    ver = struct.unpack_from('<I', data, 23)[0]
    big = ver >= 7500                       # 64-bit node headers from 7.5

    def read_prop(p):
        t = chr(data[p]); p += 1
        if t == 'Y': return struct.unpack_from('<h', data, p)[0], p + 2
        if t == 'C': return data[p] != 0, p + 1
        if t == 'I': return struct.unpack_from('<i', data, p)[0], p + 4
        if t == 'F': return struct.unpack_from('<f', data, p)[0], p + 4
        if t == 'D': return struct.unpack_from('<d', data, p)[0], p + 8
        if t == 'L': return struct.unpack_from('<q', data, p)[0], p + 8
        if t in 'SR':
            n = struct.unpack_from('<I', data, p)[0]; p += 4
            b = data[p:p + n]
            return (b.decode('utf-8', 'replace') if t == 'S' else b), p + n
        if t in 'fdlib':
            n, enc, clen = struct.unpack_from('<III', data, p); p += 12
            raw = data[p:p + clen]; p += clen
            if enc == 1: raw = zlib.decompress(raw)
            dt = {'f': '<f4', 'd': '<f8', 'l': '<i8', 'i': '<i4', 'b': 'u1'}[t]
            return np.frombuffer(raw, dtype=dt, count=n), p
        raise ValueError(f'unknown FBX property type {t!r}')

    def read_node(p):
        if big:
            end, nprop, _ = struct.unpack_from('<QQQ', data, p); p += 24
        else:
            end, nprop, _ = struct.unpack_from('<III', data, p); p += 12
        nl = data[p]; p += 1
        name = data[p:p + nl].decode(); p += nl
        if end == 0: return None, p
        props = []
        for _ in range(nprop):
            v, p = read_prop(p); props.append(v)
        kids = []
        while p < end:
            k, p = read_node(p)
            if k is None: break
            kids.append(k)
        return {'name': name, 'props': props, 'kids': kids}, end

    nodes, pos = [], 27
    while pos < len(data):
        n, pos = read_node(pos)
        if n is None: break
        nodes.append(n)
    return nodes


def read_mesh(path):
    """Vertices (n × 3, the file's own units and axes, before the model transform) and polygons (lists of indices)."""
    nodes = read_nodes(path)
    objects = next(n for n in nodes if n['name'] == 'Objects')
    geo = next(k for k in objects['kids'] if k['name'] == 'Geometry')
    kid = lambda name: next(k for k in geo['kids'] if k['name'] == name)['props'][0]
    V = np.asarray(kid('Vertices'), dtype=np.float64).reshape(-1, 3)
    polys, cur = [], []
    for i in kid('PolygonVertexIndex'):       # a negative index (−i − 1) ends a polygon
        i = int(i)
        if i < 0:
            cur.append(-i - 1); polys.append(cur); cur = []
        else:
            cur.append(i)
    return V, polys
