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

"""Pure helpers of isaac_scene: model:// resolution and rigid-body prim lookup."""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
pytest.importorskip('geometry_msgs')

from sobits_vla_common.isaac_scene import resolve_uri, rigid_body_child  # noqa: E402


def test_model_uri_maps_to_export_layout():
    assert (resolve_uri('model://ycb_013_apple', '/a')
            == '/a/usd/models/ycb_013_apple/ycb_013_apple.usda')


def test_other_uris_pass_through():
    assert resolve_uri('/x/y.usd', '/a') == '/x/y.usd'


def test_rigid_child_found(tmp_path):
    f = tmp_path / 'm.usda'
    f.write_text('def Xform "m" (\n)\n{\n    def Xform "body" (\n'
                 '        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]\n    )\n')
    assert rigid_body_child(str(f)) == 'body'


def test_static_model_has_no_rigid_child(tmp_path):
    f = tmp_path / 'm.usda'
    f.write_text('def Xform "m" (\n)\n{\n    def Xform "link" (\n    )\n')
    assert rigid_body_child(str(f)) is None
    assert rigid_body_child(str(tmp_path / 'missing.usda')) is None
