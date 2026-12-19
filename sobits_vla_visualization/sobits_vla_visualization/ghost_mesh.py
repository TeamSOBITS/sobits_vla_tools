# Copyright (c) 2026, Team SOBITS
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice, this
#   list of conditions and the following disclaimer.
#
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
#
# * Neither the name of the copyright holder nor the names of its
#   contributors may be used to endorse or promote products derived from this
#   software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""
Link visual geometry of a URDF as plain triangle arrays, for the tinted ghost robot.

Reads STL meshes (binary and ASCII) and box / cylinder / sphere primitives; other mesh formats
are reported as skipped. Each link's visuals are merged into one mesh in the link frame.
"""

import math
import os
import re
import struct
from typing import Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

import numpy as np

from sobits_vla_visualization.kinematics import _rpy_matrix

Mesh = Tuple[np.ndarray, np.ndarray]  # (vertices Nx3, triangle indices Mx3)


def read_stl(path: str) -> Mesh:
    with open(path, 'rb') as f:
        data = f.read()
    n = struct.unpack('<I', data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:
        rec = np.frombuffer(data, count=n, offset=84, dtype=np.dtype(
            [('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
        v = rec['v'].reshape(-1, 3).astype(np.float64)
    else:
        v = np.array(re.findall(rb'vertex\s+(\S+)\s+(\S+)\s+(\S+)', data), dtype=np.float64)
        v = v.reshape(-1, 3)
    return v, np.arange(len(v)).reshape(-1, 3)


def box(size) -> Mesh:
    h = np.asarray(size, float) / 2
    v = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float) * h
    f = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                  [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    return v, f


def cylinder(radius: float, length: float, n: int = 24) -> Mesh:
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([radius * np.cos(a), radius * np.sin(a)], 1)
    v = np.vstack([np.c_[ring, np.full(n, -length / 2)], np.c_[ring, np.full(n, length / 2)],
                   [[0, 0, -length / 2], [0, 0, length / 2]]])
    f = []
    for i in range(n):
        j = (i + 1) % n
        f += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    return v, np.array(f)


def sphere(radius: float, n: int = 12) -> Mesh:
    th, ph = np.linspace(0, math.pi, n // 2 + 1), np.linspace(0, 2 * math.pi, n, endpoint=False)
    v = np.array([[radius * math.sin(t) * math.cos(p), radius * math.sin(t) * math.sin(p),
                   radius * math.cos(t)] for t in th for p in ph])
    f = []
    for r in range(n // 2):
        for c in range(n):
            a, b = r * n + c, r * n + (c + 1) % n
            f += [[a, a + n, b], [b, a + n, b + n]]
    return v, np.array(f)


def _floats(text: Optional[str], default) -> List[float]:
    return [float(x) for x in text.split()] if text else list(default)


def _geometry(geom: ET.Element, skipped: List[str]) -> Optional[Mesh]:
    mesh, prim = geom.find('mesh'), list(geom)
    if mesh is not None:
        path = re.sub(r'^file://', '', mesh.get('filename', ''))
        if not path.lower().endswith('.stl') or not os.path.isfile(path):
            skipped.append(path)
            return None
        v, f = read_stl(path)
        return v * _floats(mesh.get('scale'), (1, 1, 1)), f
    if not prim:
        return None
    p = prim[0]
    if p.tag == 'box':
        return box(_floats(p.get('size'), (0, 0, 0)))
    if p.tag == 'cylinder':
        return cylinder(float(p.get('radius', 0)), float(p.get('length', 0)))
    if p.tag == 'sphere':
        return sphere(float(p.get('radius', 0)))
    return None


def link_meshes(urdf_xml: str) -> Tuple[Dict[str, Mesh], List[str]]:
    """Merge the visuals of each link into one mesh (link frame); list unreadable files."""
    out: Dict[str, Mesh] = {}
    skipped: List[str] = []
    for link in ET.fromstring(urdf_xml).iter('link'):
        parts = []
        for vis in link.findall('visual'):
            geom = vis.find('geometry')
            m = _geometry(geom, skipped) if geom is not None else None
            if m is None or not len(m[1]):
                continue
            o = vis.find('origin')
            xyz = _floats(o.get('xyz') if o is not None else None, (0, 0, 0))
            rpy = _floats(o.get('rpy') if o is not None else None, (0, 0, 0))
            parts.append((m[0] @ _rpy_matrix(*rpy).T + xyz, m[1]))
        if parts:
            offsets = np.cumsum([0] + [len(v) for v, _ in parts[:-1]])
            out[link.get('name')] = (np.vstack([v for v, _ in parts]),
                                     np.vstack([f + o for (_, f), o in zip(parts, offsets)]))
    return out, skipped


def simplify(v: np.ndarray, f: np.ndarray, cell: float = 0.003) -> Mesh:
    """Snap vertices to a `cell` grid, merge them, drop collapsed triangles (cheap decimation)."""
    q = np.round(v / cell).astype(np.int64)
    q -= q.min(0)
    span = q.max(0) + 1
    keys, inv = np.unique((q[:, 0] * span[1] + q[:, 1]) * span[2] + q[:, 2], return_inverse=True)
    inv = inv.reshape(-1)
    nv = np.zeros((len(keys), 3))
    np.add.at(nv, inv, v)
    nv /= np.bincount(inv, minlength=len(keys))[:, None]
    nf = inv[f]
    keep = (nf[:, 0] != nf[:, 1]) & (nf[:, 1] != nf[:, 2]) & (nf[:, 0] != nf[:, 2])
    return nv, nf[keep]


def simplify_all(meshes: Dict[str, Mesh], max_tris: int = 80_000,
                 cells=(0.003, 0.006, 0.01, 0.015, 0.025)) -> Dict[str, Mesh]:
    """Coarsen the grid until the robot fits `max_tris` (the ghost is drawn every episode)."""
    out = meshes
    for cell in cells:  # each pass starts from the previous one: coarse grids see fewer vertices
        out = {k: simplify(v, f, cell) for k, (v, f) in out.items()}
        if sum(len(f) for _, f in out.values()) <= max_tris:
            break
    return out


def flat_normals(v: np.ndarray, f: np.ndarray) -> Mesh:
    """Unshare vertices so each triangle gets its own normal (crisp edges on CAD meshes)."""
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return tri.reshape(-1, 3), np.repeat(n, 3, axis=0)
