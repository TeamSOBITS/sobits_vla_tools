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

"""Pose records in the yubi-sw (rebake) layout: absolute, per-step body deltas, freshness."""

from pathlib import Path
import sys
import types

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sobits_vla_rosbag_conversion.offline_tf_tree import OfflineTFTree  # noqa: E402
from sobits_vla_rosbag_conversion.sync.poses import (  # noqa: E402
    body_delta7, episode_pose_records, pose_record_features, pose_record_values,
)

FPS = 10
TF_HZ = 50


def _msg(t_s, parent, child, xyz, yaw):
    ns = types.SimpleNamespace
    q = Rotation.from_euler('z', yaw).as_quat()
    sec = int(t_s)
    return ns(transforms=[ns(
        header=ns(frame_id=parent, stamp=ns(sec=sec, nanosec=int(round((t_s - sec) * 1e9)))),
        child_frame_id=child,
        transform=ns(translation=ns(x=xyz[0], y=xyz[1], z=xyz[2]),
                     rotation=ns(x=q[0], y=q[1], z=q[2], w=q[3])),
    )])


def _tree(gap=(None, None), max_age_s=0.5):
    """Build base -> ee (x = 0.4 t, yaw = 90 deg + 0.5 t, 2 s) and a static base -> cam."""
    tree = OfflineTFTree(max_age_ns=int(max_age_s * 1e9))
    for i in range(2 * TF_HZ + 1):
        t = i / TF_HZ
        if gap[0] is not None and gap[0] < t <= gap[1]:
            continue
        pose = ((0.4 * t, 0.0, 0.1), np.pi / 2 + 0.5 * t)
        tree.ingest(_msg(t, 'base', 'ee', *pose), is_static=False)
    tree.ingest(_msg(0.0, 'base', 'cam', (0.0, 0.0, 1.0), 0.0), is_static=True)
    return tree


def _mat(rec7):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(rec7[3:7]).as_matrix()
    m[:3, 3] = rec7[:3]
    return m


def _ns(t):
    return int(round(t * 1e9))


# Kept rows at jittered camera times, as the converter emits them (not exactly 1/fps apart).
ROWS = [0.5, 0.6, 0.733, 0.8, 0.9, 1.033, 1.1]


def _records(tree=None, rows=ROWS):
    return episode_pose_records(tree or _tree(), 'ee', 'base', [_ns(t) for t in rows], FPS)


def test_absolute_is_pose_at_the_row():
    rec = _records(rows=[1.0])[0]
    np.testing.assert_allclose(rec['absolute'][:3], [0.4, 0.0, 0.1], atol=1e-6)
    yaw = Rotation.from_quat(rec['absolute'][3:7]).as_euler('xyz')[2]
    np.testing.assert_allclose(yaw, np.pi / 2 + 0.5, atol=1e-6)


def test_chaining_action_deltas_rebuilds_the_absolutes():
    recs = _records()
    chained = _mat(recs[0]['absolute'])
    for k in range(1, len(recs)):
        chained = chained @ _mat(recs[k - 1]['action_relative'])
        np.testing.assert_allclose(chained, _mat(recs[k]['absolute']), atol=1e-5)


def test_observation_delta_is_the_previous_action_delta():
    recs = _records()
    np.testing.assert_allclose(recs[0]['relative'], [0, 0, 0, 0, 0, 0, 1], atol=1e-7)
    for k in range(1, len(recs)):
        np.testing.assert_allclose(recs[k]['relative'], recs[k - 1]['action_relative'], atol=1e-7)


def test_last_action_delta_looks_one_period_ahead():
    tree = _tree()
    last = _records(tree)[-1]
    nxt = _records(tree, rows=[ROWS[-1] + 1.0 / FPS])[0]
    np.testing.assert_allclose(_mat(last['absolute']) @ _mat(last['action_relative']),
                               _mat(nxt['absolute']), atol=1e-5)


def test_delta_is_in_the_hand_frame():
    # World +x motion seen from a hand yawed ~2 rad: mostly along the hand's -y, not its x.
    d = _records(rows=[1.0, 1.1])[0]['action_relative']
    assert d[1] < -0.03 and abs(d[0]) < 0.03 and d[6] >= 0.0


def test_unresolvable_row_raises():
    import pytest
    with pytest.raises(ValueError):
        _records(_tree(max_age_s=0.05), rows=[1.9, 2.0])


def test_freshness_flags_a_held_pose():
    recs = _records(_tree(gap=(0.95, 1.2)), rows=[0.9, 1.0, 1.1])  # held within max_age
    assert [r['is_fresh'][0] for r in recs] == [1.0, 1.0, 0.0]


def test_absolute_quaternion_stays_continuous():
    recs = _records()
    for a, b in zip(recs, recs[1:]):
        assert float(np.dot(a['absolute'][3:7], b['absolute'][3:7])) > 0.0


def test_body_delta_quat_has_nonnegative_w():
    a, b = np.eye(4), np.eye(4)
    b[:3, :3] = Rotation.from_euler('z', 3.0).as_matrix()
    d = body_delta7(a, b)
    assert d[6] >= 0.0
    np.testing.assert_allclose(Rotation.from_quat(d[3:7]).as_euler('xyz')[2], 3.0, atol=1e-6)


def test_newest_stamp_and_static_chain():
    tree = _tree()
    assert tree.newest_stamp('base', 'ee', _ns(1.01)) == _ns(1.0)
    assert tree.newest_stamp('base', 'cam', _ns(1.0)) is None
    assert tree.newest_stamp('base', 'nowhere', _ns(1.0)) is None


def test_features_and_values_share_keys():
    feats = pose_record_features('right')
    assert list(feats) == [
        'observation.pose.right.absolute', 'observation.pose.right.relative',
        'observation.pose.right.absolute.is_fresh',
        'action.pose.right.relative', 'action.pose.right.relative.is_fresh',
    ]
    vals = pose_record_values('right', _records(rows=[1.0])[0])
    assert list(vals) == list(feats)
    for key, ft in feats.items():
        assert vals[key].shape == ft['shape'] and vals[key].dtype == np.float32


def test_synthesizer_attaches_records_to_kept_frames():
    from sobits_vla_rosbag_conversion.frame_synthesizer import FrameSynthesizer
    synth = types.SimpleNamespace(ee_action_specs=[('right', 'ee', 'base')], fps=FPS)
    frames = [(t, {}) for t in ROWS]
    FrameSynthesizer._attach_pose_records(synth, frames, _tree())
    assert all(set(f) == set(pose_record_features('right')) for _, f in frames)
    absolute = frames[2][1]['observation.pose.right.absolute'].numpy()
    np.testing.assert_allclose(absolute[:3], [0.4 * 0.72, 0.0, 0.1], atol=1e-6)  # 50 Hz /tf held
