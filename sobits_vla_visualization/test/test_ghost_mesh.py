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

"""Ghost meshes: STL reading, primitives, visual origins, decimation, flat normals."""

import struct

import numpy as np
from sobits_vla_visualization import ghost_mesh as g


def _write_stl(path, tris):
    with open(path, 'wb') as f:
        f.write(b'solid but binary'.ljust(80, b' ') + struct.pack('<I', len(tris)))
        for t in tris:
            f.write(struct.pack('<12fH', 0, 0, 1, *np.ravel(t), 0))


def test_binary_stl_even_when_header_says_solid(tmp_path):
    p = tmp_path / 'a.stl'
    _write_stl(p, [[[0, 0, 0], [1, 0, 0], [0, 1, 0]]])
    v, f = g.read_stl(str(p))
    assert v.shape == (3, 3) and f.tolist() == [[0, 1, 2]]


def test_ascii_stl(tmp_path):
    p = tmp_path / 'a.stl'
    p.write_text('solid x\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\n'
                 'vertex 0 1 0\nendloop\nendfacet\nendsolid x\n')
    v, f = g.read_stl(str(p))
    assert np.allclose(v[1], [1, 0, 0]) and len(f) == 1


def test_primitives_are_closed_and_sized():
    v, f = g.box([0.2, 0.4, 0.6])
    assert np.allclose(v.max(0), [0.1, 0.2, 0.3]) and len(f) == 12
    v, f = g.cylinder(0.1, 0.5)
    assert np.isclose(np.abs(v[:, 2]).max(), 0.25) and f.max() < len(v)
    v, f = g.sphere(0.3)
    assert np.allclose(np.linalg.norm(v, axis=1), 0.3) and f.max() < len(v)


def test_link_meshes_apply_origin_scale_and_report_skipped(tmp_path):
    p = tmp_path / 'm.stl'
    _write_stl(p, [[[0, 0, 0], [1, 0, 0], [0, 1, 0]]])
    urdf = f"""<robot name="r"><link name="a">
      <visual><origin xyz="1 0 0" rpy="0 0 1.5707963"/>
        <geometry><mesh filename="file://{p}" scale="2 2 2"/></geometry></visual>
      <visual><geometry><box size="1 1 1"/></geometry></visual>
      <visual><geometry><mesh filename="/nope/x.dae"/></geometry></visual></link>
      <link name="empty"/></robot>"""
    meshes, skipped = g.link_meshes(urdf)
    assert list(meshes) == ['a'] and skipped == ['/nope/x.dae']
    v, f = meshes['a']
    assert np.allclose(v[1], [1, 2, 0], atol=1e-6)  # (2,0,0) turned 90 deg, then shifted
    assert len(f) == 13 and f.max() == len(v) - 1


def test_simplify_merges_close_vertices_and_drops_slivers():
    v = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [1e-4, 0, 0]], float)
    nv, nf = g.simplify(v, np.array([[0, 1, 2], [0, 3, 1]]), cell=0.01)
    assert len(nv) == 3 and len(nf) == 1


def test_flat_normals_one_per_corner():
    v, n = g.flat_normals(*g.box([1, 1, 1]))
    assert v.shape == n.shape == (36, 3)
    assert np.allclose(np.linalg.norm(n, axis=1), 1)


def test_simplify_all_meets_the_budget():
    meshes = {'s': g.sphere(0.1, n=48), 'c': g.cylinder(0.05, 0.3, n=64)}
    full = sum(len(f) for _, f in meshes.values())
    out = g.simplify_all(meshes, max_tris=full // 4, cells=(0.001, 0.02, 0.05))
    assert sum(len(f) for _, f in out.values()) <= full // 4
