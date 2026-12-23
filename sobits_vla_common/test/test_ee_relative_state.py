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

"""UMI-style relative EE state: pose records inv(T_{t-1}) . T_t in the ee.<arm>.* state slots."""

import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_common.ee_relative import (  # noqa: E402
    ee_groups_from_names, pose_record_key, relative_pose7, to_relative_ee, to_relative_state,
)
from sobits_vla_common.ee_relative_processor import (  # noqa: E402
    EERelativeActionsProcessorStep, EERelativeStateProcessorStep, insert_ee_relative_state_step,
    insert_ee_relative_steps, relative_state_period,
)
from sobits_vla_common.ee_relative_stats import (  # noqa: E402
    compute_relative_state_stats, record_vs_state_error, relative_state_frames,
)
from sobits_vla_common.lerobot_adapter import (  # noqa: E402
    FeatureType, NormalizationMode, NormalizerProcessorStep, OBS_STATE, PolicyFeature,
    PolicyProcessorPipeline, TransitionKey, UnnormalizerProcessorStep,
)
from sobits_vla_common.robot_descriptor import ee_action_features  # noqa: E402
import torch  # noqa: E402

NAMES = ['finger_l', 'finger_r'] + ee_action_features('left', 'rotvec') + \
    ee_action_features('right', 'rotvec')


def _pose7(n, seed):
    rng = np.random.default_rng(seed)
    quat = Rotation.random(n, random_state=seed).as_quat()
    return np.concatenate((rng.normal(size=(n, 3)), quat), 1)


def _scipy_rel(prev, cur):
    rp, rc = Rotation.from_quat(prev[:, 3:]), Rotation.from_quat(cur[:, 3:])
    p = rp.inv().apply(cur[:, :3] - prev[:, :3])
    return p, (rp.inv() * rc)


def test_relative_pose7_matches_scipy():
    prev, cur = _pose7(20, 1), _pose7(20, 2)
    rel = relative_pose7(torch.tensor(prev), torch.tensor(cur)).numpy()
    p, r = _scipy_rel(prev, cur)
    np.testing.assert_allclose(rel[:, :3], p, atol=1e-9)
    assert (Rotation.from_quat(rel[:, 3:]) * r.inv()).magnitude().max() < 1e-9
    assert (rel[:, 6] >= 0).all()


def _state_from_pose7(left, right, fingers):
    rv = lambda q: Rotation.from_quat(q).as_rotvec()  # noqa: E731
    return np.concatenate(
        (fingers, left[:, :3], rv(left[:, 3:]), right[:, :3], rv(right[:, 3:])), 1)


def test_to_relative_state_replaces_only_ee_slots():
    left, right = _pose7(5, 3), _pose7(5, 4)
    fingers = np.random.default_rng(5).uniform(size=(5, 2))
    state = torch.tensor(_state_from_pose7(left, right, fingers))
    recs = {'left': torch.tensor(_pose7(5, 6)), 'right': torch.tensor(_pose7(5, 7))}
    out = to_relative_state(state, recs, ee_groups_from_names(NAMES, NAMES)).numpy()
    np.testing.assert_allclose(out[:, :2], fingers)
    for arm, sl in (('left', slice(2, 8)), ('right', slice(8, 14))):
        rec = recs[arm].numpy()
        np.testing.assert_allclose(out[:, sl][:, :3], rec[:, :3])
        got = Rotation.from_rotvec(out[:, sl][:, 3:])
        assert (got * Rotation.from_quat(rec[:, 3:]).inv()).magnitude().max() < 1e-9


def test_records_from_consecutive_states_have_no_gap():
    left, right = _pose7(12, 8), _pose7(12, 9)
    episode = np.array([0] * 6 + [1] * 6)
    states = _state_from_pose7(left, right, np.zeros((12, 2)))
    recs = {}
    for arm, poses in (('left', left), ('right', right)):
        rel = np.tile([0, 0, 0, 0, 0, 0, 1.0], (12, 1))
        same = np.flatnonzero(episode[1:] == episode[:-1]) + 1
        rel[same] = relative_pose7(
            torch.tensor(poses[same - 1]), torch.tensor(poses[same])).numpy()
        recs[arm] = rel
    groups = ee_groups_from_names(NAMES, NAMES)
    gap_m, gap_rad = record_vs_state_error(states, recs, episode, groups)
    assert gap_m < 1e-6 and gap_rad < 1e-5
    frames = relative_state_frames(states, recs, groups)
    stats = compute_relative_state_stats(states, recs, groups)
    np.testing.assert_allclose(stats['mean'], frames.mean(0), atol=1e-5)
    assert record_vs_state_error(states, {'left': recs['right'], 'right': recs['left']},
                                 episode, groups)[0] > 0.1


def _pipelines():
    D = len(NAMES)
    stats = {k: {'mean': torch.zeros(D), 'std': torch.ones(D)} for k in ('action', OBS_STATE)}
    feats = {OBS_STATE: PolicyFeature(type=FeatureType.STATE, shape=(D,)),
             'action': PolicyFeature(type=FeatureType.ACTION, shape=(D,))}
    norm = {FeatureType.STATE: NormalizationMode.MEAN_STD,
            FeatureType.ACTION: NormalizationMode.MEAN_STD}
    pre = PolicyProcessorPipeline(
        steps=[NormalizerProcessorStep(features=feats, norm_map=norm, stats=stats)])
    post = PolicyProcessorPipeline(steps=[UnnormalizerProcessorStep(
        features={'action': feats['action']}, norm_map=norm, stats=stats)])
    return pre, post


def test_state_step_after_action_step_keeps_actions_on_the_absolute_pose():
    pre, post = _pipelines()
    with pytest.raises(ValueError):
        insert_ee_relative_state_step(pre, NAMES, 10.0)
    assert relative_state_period(pre) is None
    rel_step, _ = insert_ee_relative_steps(pre, post, NAMES, NAMES)
    with pytest.raises(ValueError, match='fps'):
        insert_ee_relative_state_step(pre, NAMES, 0.0)
    insert_ee_relative_state_step(pre, NAMES, 10.0)
    insert_ee_relative_state_step(pre, NAMES, 10.0)
    assert relative_state_period(pre) == pytest.approx(0.1)
    assert [type(s) for s in pre.steps] == [
        EERelativeActionsProcessorStep, EERelativeStateProcessorStep, NormalizerProcessorStep]

    B = 4
    state = torch.tensor(_state_from_pose7(_pose7(B, 10), _pose7(B, 11), np.zeros((B, 2))),
                         dtype=torch.float32)
    action = torch.tensor(_state_from_pose7(_pose7(B, 12), _pose7(B, 13), np.ones((B, 2))),
                          dtype=torch.float32)
    recs = {pose_record_key('left'): torch.tensor(_pose7(B, 14), dtype=torch.float32),
            pose_record_key('right'): torch.tensor(_pose7(B, 15), dtype=torch.float32)}
    tr = {TransitionKey.OBSERVATION: {OBS_STATE: state, **recs}, TransitionKey.ACTION: action}
    out = pre.steps[1](pre.steps[0](tr))
    groups = ee_groups_from_names(NAMES, NAMES)
    want_state = to_relative_state(state, {'left': recs[pose_record_key('left')],
                                           'right': recs[pose_record_key('right')]}, groups)
    torch.testing.assert_close(out[TransitionKey.OBSERVATION][OBS_STATE], want_state)
    torch.testing.assert_close(out[TransitionKey.ACTION], to_relative_ee(action, state, groups))
    torch.testing.assert_close(rel_step.get_cached_state(), state)
    torch.testing.assert_close(tr[TransitionKey.OBSERVATION][OBS_STATE], state)


def test_state_step_needs_the_records_and_broadcasts_an_unbatched_one():
    step = EERelativeStateProcessorStep(enabled=True, state_names=NAMES)
    state = torch.zeros(1, len(NAMES))
    with pytest.raises(KeyError, match='observation.pose.left.relative'):
        step({TransitionKey.OBSERVATION: {OBS_STATE: state}})
    rec = torch.tensor([0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0])
    out = step({TransitionKey.OBSERVATION: {
        OBS_STATE: state, pose_record_key('left'): rec, pose_record_key('right'): rec}})
    got = out[TransitionKey.OBSERVATION][OBS_STATE][0, 2:5].numpy()
    np.testing.assert_allclose(got, [0.1, 0.2, 0.3], atol=1e-6)
    assert step.get_config() == {'enabled': True, 'state_names': NAMES, 'fps': 0.0}
    with pytest.raises(RuntimeError, match='fps'):
        relative_state_period(SimpleNamespace(steps=[step]))
