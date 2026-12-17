"""Run inside Blender (called by tools/build_mesh.py):

    blender -b --factory-startup --python blender_remesh.py -- <in.npz> <out.npz> <target quads>

Remeshes the dense mesh (in.npz: V vertices, P polygons as a flat index list + polygon sizes) into evenly sized
quads with QuadriFlow (mirror symmetric, sharp edges kept), triangulates, and writes out.npz (V, T).
Even edges matter here: the breast vertices are moved by a smooth displacement field, and the long thin
triangles of an ordinary decimation fold and shade badly when they stretch.
"""
import sys

import bmesh
import bpy
import numpy as np

argv = sys.argv[sys.argv.index('--') + 1:]
src, dst, faces = argv[0], argv[1], int(argv[2])
d = np.load(src)
V, flat, sizes = d['V'], d['P'], d['S']
polys, o = [], 0
for n in sizes:
    polys.append(flat[o:o + n].tolist()); o += n

bpy.ops.wm.read_factory_settings(use_empty=True)
me = bpy.data.meshes.new('body')
me.from_pydata(V.tolist(), [], polys)
me.validate()
ob = bpy.data.objects.new('body', me)
bpy.context.scene.collection.objects.link(ob)
bpy.context.view_layer.objects.active = ob
ob.select_set(True)
r = bpy.ops.object.quadriflow_remesh(mode='FACES', target_faces=faces, use_mesh_symmetry=True,
                                     use_preserve_sharp=True, use_preserve_boundary=True,
                                     smooth_normals=False, seed=0)
if 'FINISHED' not in r:
    raise SystemExit('QuadriFlow failed: %r' % (r,))
bm = bmesh.new()
bm.from_mesh(ob.data)
bmesh.ops.triangulate(bm, faces=bm.faces[:])
bm.verts.ensure_lookup_table()
P = np.array([v.co[:] for v in bm.verts], dtype=np.float32)
T = np.array([[v.index for v in f.verts] for f in bm.faces], dtype=np.int32)
np.savez(dst, V=P, T=T)
print('REMESH', len(P), 'vertices', len(T), 'triangles')
