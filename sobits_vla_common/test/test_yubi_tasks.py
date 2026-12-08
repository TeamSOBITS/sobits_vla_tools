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

"""The YUBI task files (config/tasks, moved from sobits_sim_worlds on 2026-12-08) reproduce the M0 reset baseline
(test/reset_baseline, recorded from the old world_reset_*.yaml) call for call with sobits_sim_worlds' WorldResetter,
and keep the poses deploy_node reads for its logger baselines."""

import json
import random
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
BASELINE = sorted((PKG / 'test' / 'reset_baseline').glob('world_reset_*.json'))

spec = pytest.importorskip('sobits_sim_worlds.scene.spec')
resetter = pytest.importorskip('sobits_sim_worlds.randomization.resetter')


def record(scene, seed, resets):
    """Every set_pose / remove call of `resets` resets per preset (test/reset_baseline of sobits_sim_worlds)."""
    calls = []

    def set_pose(name, *pose):
        calls.append(['set_pose', name] + [round(v, 9) for v in pose])
        return True

    def remove(name):
        calls.append(['remove', name])
        return True

    random.seed(seed)
    out = {}
    r = resetter.WorldResetter(scene, set_pose, remove_fn=remove)
    for preset in scene['presets']:
        runs = []
        for _ in range(resets):
            calls.clear()
            result = r.reset(preset)
            runs.append({'success': result.success, 'placed': result.models_placed, 'calls': list(calls)})
        out[preset] = runs
    return out


@pytest.mark.parametrize('data', BASELINE, ids=lambda p: p.stem)
def test_task_reproduces_reset_baseline(data):
    want = json.loads(data.read_text())
    task = spec.load(PKG / 'config' / 'tasks' / (data.stem[len('world_reset_'):] + '.yaml'))
    assert record(task.resetter_scene(), want['seed'], want['resets']) == want['presets']


def test_world_reset_configs_name_their_task():
    """Each YUBI world_reset config names a task of this package that exists."""
    for cfg in sorted((PKG / 'config').glob('world_reset_*yubi*.yaml')):
        name = next(line.split('"')[1] for line in cfg.read_text().splitlines() if line.strip().startswith('scene:'))
        assert name.startswith('sobits_vla_common/'), cfg.name
        assert (PKG / 'config' / 'tasks' / (name.split('/', 1)[1] + '.yaml')).is_file(), cfg.name


def test_logger_baseline_pose():
    task = spec.load(PKG / 'config' / 'tasks' / 'sobit_home_isaac_yubi.yaml')
    assert task.model_pose('can_simple', 'sobit_home')['y'] == pytest.approx(1.201)
