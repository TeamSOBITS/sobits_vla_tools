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

"""Mesh uris of task obstacles (geometry.file): model://, package://, file:// and plain paths."""

import os

import pytest
from sobits_vla_scripted.planning_scene import resolve_file


def _mesh(root, rel):
    path = root / rel
    path.parent.mkdir(parents=True)
    path.write_text('solid empty\nendsolid empty\n')
    return str(path)


def test_model_uri_first_root_that_has_the_file(tmp_path):
    a, b = tmp_path / 'a', tmp_path / 'b'
    a.mkdir()
    want = _mesh(b, 'rcw26_shelf/meshes/shelf.glb')
    assert resolve_file('model://rcw26_shelf/meshes/shelf.glb', [a, b]) == want
    first = _mesh(a, 'rcw26_shelf/meshes/shelf.glb')
    assert resolve_file('model://rcw26_shelf/meshes/shelf.glb', [a, b]) == first


def test_model_uri_missing_names_the_roots(tmp_path):
    with pytest.raises(FileNotFoundError, match='model://nope/mesh.stl'):
        resolve_file('model://nope/mesh.stl', [tmp_path])


def test_package_uri_uses_the_share_dir(monkeypatch):
    import ament_index_python.packages as pkgs
    monkeypatch.setattr(pkgs, 'get_package_share_directory', lambda p: '/share/' + p)
    assert resolve_file('package://some_pkg/meshes/m.stl') == '/share/some_pkg/meshes/m.stl'


def test_file_uri_and_paths_pass_through():
    assert resolve_file('file:///tmp/m.stl') == '/tmp/m.stl'
    assert resolve_file('/tmp/m.stl') == '/tmp/m.stl'
    assert resolve_file('~/m.stl') == os.path.expanduser('~/m.stl')


def test_shelf_of_the_tomato_tasks_resolves():
    """The shelf of task_tomato_*.yaml, from sobits_sim_worlds' own model roots."""
    pytest.importorskip('sobits_sim_worlds.assets.sdf_models')
    path = resolve_file('model://rcw26_shelf/meshes/shelf.glb')
    assert path.endswith(os.path.join('rcw26_shelf', 'meshes', 'shelf.glb'))
    assert os.path.isfile(path)
