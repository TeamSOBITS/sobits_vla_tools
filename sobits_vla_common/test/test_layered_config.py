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

import os

import pytest
from sobits_vla_common import layered_config as lc
import yaml


def _w(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return str(path)


@pytest.fixture
def pkg(tmp_path):
    cfg = tmp_path / 'pkg' / 'config'
    _w(cfg / 'base.yaml', {'/**': {'ros__parameters': {
        'model': {'repo_id': 'x', 'device': 'cuda'}, 'robot': {'groups': [1, 2]},
        'ee_servo': {'servo_params_file': 'servo.yaml'}, 'drop_me': 3}}})
    _w(cfg / 'servo.yaml', {'a': 1})
    return cfg


def test_plain_file_is_returned_as_is(pkg):
    assert lc.resolve(str(pkg / 'base.yaml'), '', config_dir=str(pkg)) == str(pkg / 'base.yaml')


def test_override_merges_onto_a_package_stem(pkg, tmp_path):
    params = {'model': {'repo_id': 'org/ckpt'}, 'robot': {'groups': [3]}, 'drop_me': '__unset__'}
    over = _w(tmp_path / 'exp' / 'config' / 'run.yaml',
              {'extends': 'base', '/**': {'ros__parameters': params}})
    out = lc.resolve(over, '', config_dir=str(pkg), out_dir=str(tmp_path / 'cache'))
    p = yaml.safe_load(open(out))['/**']['ros__parameters']
    assert p['model'] == {'repo_id': 'org/ckpt', 'device': 'cuda'}
    assert p['robot']['groups'] == [3] and 'drop_me' not in p
    assert p['ee_servo']['servo_params_file'] == str(pkg / 'servo.yaml')
    assert 'extends' not in yaml.safe_load(open(out))


def test_relative_files_resolve_next_to_their_own_layer(pkg, tmp_path):
    exp = tmp_path / 'exp' / 'config'
    _w(exp / 'servo.yaml', {'b': 2})
    over = _w(exp / 'run.yaml', {'extends': 'base', '/**': {'ros__parameters': {
        'ee_servo': {'servo_params_file': 'servo.yaml'}}}})
    p = lc.load(over, config_dir=str(pkg))['/**']['ros__parameters']
    assert p['ee_servo']['servo_params_file'] == str(exp / 'servo.yaml')


def test_chain_and_relative_extends(pkg, tmp_path):
    exp = tmp_path / 'exp' / 'config'
    _w(exp / 'mid.yaml', {'extends': 'base', 'k': 1})
    top = _w(exp / 'top.yaml', {'extends': './mid.yaml', 'k': 2})
    d = lc.load(top, config_dir=str(pkg))
    assert d['k'] == 2 and d['/**']['ros__parameters']['model']['repo_id'] == 'x'


def test_cycle_and_missing_base_raise(pkg, tmp_path):
    exp = tmp_path / 'exp'
    _w(exp / 'a.yaml', {'extends': './b.yaml'})
    _w(exp / 'b.yaml', {'extends': './a.yaml'})
    with pytest.raises(ValueError, match='cycle'):
        lc.load(str(exp / 'a.yaml'), config_dir=str(pkg))
    _w(exp / 'c.yaml', {'extends': 'nope'})
    with pytest.raises(FileNotFoundError):
        lc.load(str(exp / 'c.yaml'), config_dir=str(pkg))


def test_same_content_same_cache_file(pkg, tmp_path):
    over = _w(tmp_path / 'run.yaml', {'extends': 'base', 'k': 1})
    a = lc.resolve(over, '', config_dir=str(pkg), out_dir=str(tmp_path / 'c'))
    b = lc.resolve(over, '', config_dir=str(pkg), out_dir=str(tmp_path / 'c'))
    assert a == b and os.path.isfile(a)
