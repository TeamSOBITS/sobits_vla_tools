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

"""descriptor_args of a conversion: the parameter, else the recordings' own (one per dataset)."""
import json
import logging
import os
from types import SimpleNamespace

import pytest

from sobits_vla_rosbag_conversion.conversion_node import RosbagConversionNode


def _node(root, meta_file=''):
    node = SimpleNamespace(rosbag_directory=str(root), recorded_bags_meta_file=meta_file,
                           log=logging.getLogger('test'))
    node._discover_meta_files = lambda: RosbagConversionNode._discover_meta_files(node)
    return node


def _meta(directory, args):
    os.makedirs(directory, exist_ok=True)
    info = {'robot_info': {'name': 'yubi_floating'}}
    if args is not None:
        info['robot_info']['descriptor_args'] = args
    with open(os.path.join(directory, 'recorded_bags_meta.yaml'), 'w') as f:
        json.dump(info, f)  # JSON is YAML


def test_the_parameter_wins(tmp_path):
    """An explicit descriptor_args is used as given."""
    _meta(tmp_path / 'a', ['hand=yubi'])
    got = RosbagConversionNode._descriptor_args(_node(tmp_path), ['hand=en02_op'])
    assert got == {'hand': 'en02_op'}


def test_taken_from_the_recordings(tmp_path):
    """Without the parameter, the recordings' own args."""
    _meta(tmp_path / 'a', ['hand=en02_op'])
    _meta(tmp_path / 'b', ['hand=en02_op'])
    assert RosbagConversionNode._descriptor_args(_node(tmp_path), ['']) == {'hand': 'en02_op'}


def test_older_recordings_mean_the_defaults(tmp_path):
    """Metadata without the key (older recordings) or no input: the descriptor defaults."""
    _meta(tmp_path / 'a', None)
    assert RosbagConversionNode._descriptor_args(_node(tmp_path), ['']) == {}
    assert RosbagConversionNode._descriptor_args(_node(tmp_path / 'missing'), ['']) == {}


def test_mixed_end_effectors_are_refused(tmp_path):
    """Two variants under one rosbag_directory cannot make one dataset."""
    _meta(tmp_path / 'a', ['hand=en02_op'])
    _meta(tmp_path / 'b', ['hand=yubi', 'variant=lab'])
    with pytest.raises(RuntimeError, match='different descriptor variants'):
        RosbagConversionNode._descriptor_args(_node(tmp_path), [''])
