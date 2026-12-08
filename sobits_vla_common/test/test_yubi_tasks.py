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

"""The tasks of config/tasks (one task per file, sobits_sim_worlds ADR 0003): the YUBI tasks (moved from
sobits_sim_worlds on 2026-12-08) and the sobit_home_* tasks (its config/tasks/sobit_home.yaml, split per preset on
2026-12-08). Each reproduces its reset baseline (test/reset_baseline/<task>.json: 20 resets from seed 0) call for call
with sobits_sim_worlds' WorldResetter, keeps the poses deploy_node reads for its logger baselines, and stands on the
furniture of its world."""

import json
import math
import random
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
TASKS = PKG / 'config' / 'tasks'
BASELINE = sorted((PKG / 'test' / 'reset_baseline').glob('*.json'))

spec = pytest.importorskip('sobits_sim_worlds.scene.spec')
resetter = pytest.importorskip('sobits_sim_worlds.randomization.resetter')

# task -> (world, {model: (furniture of that world, its surface)}): where each object stands (a pose, not on_surface:)
FURNITURE = {
    'sobit_home_pear_bowl': ('rcw2026_arena', {'pear': ('laundry_desk', 'top'), 'bowl': ('laundry_desk', 'top')}),
    'sobit_home_gz_yubi_pear': ('rcw2026_arena', {'pear': ('laundry_desk', 'top'),
                                                            'bowl': ('laundry_desk', 'top')}),
    'sobit_home_gz_yubi_pear_fixed': ('rcw2026_arena', {'pear': ('laundry_desk', 'top'),
                                                                  'bowl': ('laundry_desk', 'top')}),
    'sobit_home_gz_yubi_oranges': ('rcw2026_arena', {'orange_%s' % c: ('laundry_desk', 'top') for c in 'abcd'}),
    'sobit_home_isaac_yubi_pear': ('rcw2026_arena', {'pear': ('laundry_desk', 'top')}),
    'sobit_home_isaac_yubi_pear_cuplike': ('rcw2026_arena', {'pear': ('laundry_desk', 'top')}),
    'sobit_home_can_on_shelf': ('rcw2026_arena', {'tomato_soup_can': ('bookshelf', 'level4')}),
    'sobit_home_can_on_shelf_jitter': ('rcw2026_arena', {'tomato_soup_can': ('bookshelf', 'level4')}),
    'sobit_home_can_on_table': ('rcw2026_arena', {'tomato_soup_can': ('bookshelf', 'level2')}),
    'sobit_home_isaac_yubi': ('rcw2026_arena', {'tomato_soup_can': ('bookshelf', 'level4')}),
    'tomato_can_trashbin': ('rcw2026_arena', {'tomato_soup_can': ('bookshelf', 'level2')}),  # the bin: on the floor
    'sobit_home_pickup_block': ('rcjo2026_data_collection', {'box_to_pick': ('long_table', 'top')}),
    'sobit_home_sort_seen': ('rcjo2026_arena', {'container_left': ('long_table', 'top'),
                                                'container_right': ('long_table', 'top'),
                                                'apple': ('long_table', 'top')}),
    'sobit_home_sort_unseen': ('rcjo2026_arena', {'container_left': ('long_table', 'top'),
                                                  'peach': ('long_table', 'top')}),
    'sobit_home_isaac_yubi_cup_floor': ('empty', {}),
    'sobit_home_mujoco_yubi_cup_floor': ('empty', {}),
}


def record(scene, seed, resets):
    """Every set_pose / remove call of `resets` resets of a task, seeded once (sobits_sim_worlds
    test/reset_baseline/record_reset_baseline.py)."""
    calls = []

    def set_pose(name, *pose):
        calls.append(['set_pose', name] + [round(v, 9) for v in pose])
        return True

    def remove(name):
        calls.append(['remove', name])
        return True

    random.seed(seed)
    r = resetter.WorldResetter(scene, set_pose, remove_fn=remove)
    runs = []
    for _ in range(resets):
        calls.clear()
        result = r.reset()
        runs.append({'success': result.success, 'placed': result.models_placed, 'calls': list(calls)})
    return runs


def test_every_task_has_a_baseline():
    assert sorted(p.stem for p in TASKS.glob('*.yaml')) == sorted(p.stem for p in BASELINE) == sorted(FURNITURE)


@pytest.mark.parametrize('data', BASELINE, ids=lambda p: p.stem)
def test_task_reproduces_reset_baseline(data):
    want = json.loads(data.read_text())
    task = spec.load(TASKS / (data.stem + '.yaml'))
    assert want['task'] == data.stem
    assert record(task.resetter_scene(), want['seed'], want['resets']) == want['runs']


def test_world_reset_configs_name_their_task():
    """Each world_reset config names a task of this package that exists."""
    for cfg in sorted((PKG / 'config').glob('world_reset_*.yaml')):
        name = next(line.split('"')[1] for line in cfg.read_text().splitlines() if line.strip().startswith('task:'))
        assert name.startswith('sobits_vla_common/'), cfg.name
        assert (TASKS / (name.split('/', 1)[1] + '.yaml')).is_file(), cfg.name


def test_logger_baseline_pose():
    """deploy_node's logger reads these from the task its world_reset config names."""
    assert spec.load(TASKS / 'sobit_home_isaac_yubi.yaml').model_pose('sobit_home')['y'] == pytest.approx(1.201)
    assert spec.load(TASKS / 'sobit_home_can_on_shelf.yaml').model_pose('tomato_soup_can')['z'] == pytest.approx(1.0584)
    assert spec.load(TASKS / 'sobit_home_pear_bowl.yaml').model_pose('pear')['z'] == pytest.approx(0.7337)


@pytest.mark.parametrize('task', sorted(FURNITURE))
def test_task_stands_on_the_furniture_of_its_world(task):
    """The world: of each task has the furniture its objects stand on, at their poses (within the surface, at most
    6 cm above it). A private layout (config/worlds, untracked) that is not here is skipped."""
    from sobits_sim_worlds.worldgen import layout, surfaces
    scene = spec.load(TASKS / (task + '.yaml'))
    world, where = FURNITURE[task]
    assert scene.world == world
    try:
        lay = layout.load(world)
    except FileNotFoundError:
        pytest.skip('world layout %s not here (a private layout)' % world)
    furniture = {m['name']: m for m in lay.models}
    for name, (model, surface) in where.items():
        pose = scene.model_pose(name)
        m = furniture[model]
        r = surfaces.world_rect(m['pose'], surfaces.surface(m['uri'], surface))
        yaw = float(m['pose'].get('yaw', 0.0))
        dx, dy = pose['x'] - r['x'], pose['y'] - r['y']
        u = math.cos(yaw) * dx + math.sin(yaw) * dy
        v = -math.sin(yaw) * dx + math.cos(yaw) * dy
        assert abs(u) <= r['hx'] and abs(v) <= r['hy'], (task, name)
        assert -0.005 <= pose['z'] - r['z'] <= 0.06, (task, name, pose['z'], r['z'])
