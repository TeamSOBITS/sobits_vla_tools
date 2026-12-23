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

"""Pure tests for the AIRoA-0 backend client: state packing, row unpacking, step limits."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_deploy.airoa0_policy import (  # noqa: E402
    Airoa0Config, Airoa0Policy, Airoa0Side, from_pose7, from_pose9, invert, pose7, pose9, SIDES,
    transform, transform_from_pose,
)

Rotation = pytest.importorskip('scipy.spatial.transform').Rotation

LEFT_EE = [0.4, 0.2, 0.1, 0.1, 0.2, 0.3]
RIGHT_EE = [0.4, -0.2, 0.1, 0.0, 0.0, 0.0]
IMAGE = np.zeros((480, 640, 3), np.uint8)
TIP = transform([0.033, 0.0, 0.0], np.eye(3))


def make_sides(drive_right=True):
    return {'left': Airoa0Side('left', 'lf', 'lc'),
            'right': Airoa0Side('right', 'rf', 'rc', drive=drive_right)}


def action_keys(sides):
    return [k for s in SIDES for k in sides[s].ee_keys()] + ['lf', 'rf', 'head_pan', 'x.vel']


def state_vector(sides):
    state = {'lf': 0.7, 'rf': 0.6, 'head_pan': 0.1, 'x.vel': 0.3}
    state.update(zip(sides['left'].ee_keys(), LEFT_EE))
    state.update(zip(sides['right'].ee_keys(), RIGHT_EE))
    return state


class Client:
    """Stand-in server: the left tip advances `step` m along its x per row, right stays."""

    def __init__(self, step=0.01, rows=8):
        self.step, self.rows, self.requests = step, rows, []

    def metadata(self):
        return {'state_dim': 11, 'action_dim': 20}

    def infer(self, arrays):
        self.requests.append(arrays)
        rows = []
        for k in range(self.rows):
            left = transform([self.step * (k + 1), 0.0, 0.0], np.eye(3))
            rows.append(np.concatenate([pose9(left), pose9(np.eye(4)), [0.5 - 0.01 * k, 0.9]]))
        return {'actions': np.array(rows).tolist(), 'latency_s': 0.1}


def make_policy(client=None, drive_right=True, **cfg):
    sides = make_sides(drive_right)
    policy = Airoa0Policy(Airoa0Config(sides=sides, **cfg), action_keys(sides), 8,
                          client=client or Client())
    policy.connect()
    return policy, sides


def tip_of(step, side):
    return transform_from_pose([step[k] for k in side.ee_keys()]) @ TIP


def test_pose9_round_trip():
    t = transform([0.1, -0.2, 0.3], Rotation.from_euler('xyz', [0.3, -0.5, 1.1]).as_matrix())
    assert np.allclose(from_pose9(pose9(t)), t)
    # The 6D part is the rotation's first two columns, as AIRoA's runner packs it.
    assert np.allclose(pose9(t)[3:6], t[:3, 0]) and np.allclose(pose9(t)[6:9], t[:3, 1])


def test_state_is_right_tip_in_left_tip_frame():
    policy, sides = make_policy()
    policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    sent = policy.client.requests[0]
    left = transform_from_pose(LEFT_EE) @ TIP
    right = transform_from_pose(RIGHT_EE) @ TIP
    assert np.allclose(sent['state'][:9], pose9(invert(left) @ right), atol=1e-6)
    assert np.allclose(sent['state'][9:], [0.7, 0.6])
    assert bool(sent['reset']) and sent['left_wrist_0_rgb'].shape == (480, 640, 3)


def test_rows_are_relative_to_the_tip_at_the_observation():
    policy, sides = make_policy()
    steps, _, _ = policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    assert len(steps) == 8
    anchor = transform_from_pose(LEFT_EE) @ TIP
    for k, step in enumerate(steps):
        delta = invert(anchor) @ tip_of(step, sides['left'])
        assert np.allclose(delta[:3, 3], [0.01 * (k + 1), 0.0, 0.0], atol=1e-9)
        assert np.allclose(delta[:3, :3], np.eye(3), atol=1e-9)
    assert np.allclose([steps[-1][k] for k in sides['right'].ee_keys()], RIGHT_EE)
    # Untouched keys hold the measured value; base velocities are zero.
    assert steps[0]['head_pan'] == 0.1 and steps[0]['x.vel'] == 0.0


def test_finger_rows_lead_and_clip():
    policy, sides = make_policy()
    steps, _, _ = policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    # Row k carries the opening of row k + 1; the last row repeats; 0.9 clips to 0.7854.
    assert steps[0]['lf'] == pytest.approx(0.49) and steps[-1]['lf'] == pytest.approx(0.43)
    assert steps[0]['rf'] == pytest.approx(0.7854)


def test_undriven_side_holds_pose_and_finger():
    policy, sides = make_policy(drive_right=False)
    steps, _, _ = policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    assert np.allclose([steps[3][k] for k in sides['right'].ee_keys()], RIGHT_EE)
    assert steps[3]['rf'] == 0.6


def test_next_chunk_is_anchored_on_the_last_command_while_the_arm_tracks():
    policy, sides = make_policy()
    obs = {'lc': IMAGE, 'rc': IMAGE}
    state = state_vector(sides)
    first, _, _ = policy.predict(obs, state)
    # The arm reached the last row within the lag limit: 2 cm short of it.
    reached = tip_of(first[-1], sides['left']) @ transform([-0.02, 0.0, 0.0], np.eye(3))
    measured = reached @ invert(TIP)
    state.update(zip(sides['left'].ee_keys(), [
        *measured[:3, 3], *Rotation.from_matrix(measured[:3, :3]).as_rotvec()]))
    second, _, _ = policy.predict(obs, state)
    delta = invert(tip_of(first[-1], sides['left'])) @ tip_of(second[0], sides['left'])
    assert np.allclose(delta[:3, 3], [0.01, 0.0, 0.0], atol=1e-9)
    assert not bool(policy.client.requests[1]['reset'])


def test_measured_anchor_when_the_arm_lags_or_after_reset():
    policy, sides = make_policy()
    obs = {'lc': IMAGE, 'rc': IMAGE}
    policy.predict(obs, state_vector(sides))
    # The arm never moved (8 cm behind the last row): the chunk goes on the measured tip.
    second, _, _ = policy.predict(obs, state_vector(sides))
    anchor = transform_from_pose(LEFT_EE) @ TIP
    assert np.allclose((invert(anchor) @ tip_of(second[0], sides['left']))[:3, 3],
                       [0.01, 0.0, 0.0], atol=1e-9)
    policy.reset()
    policy.predict(obs, state_vector(sides))
    assert bool(policy.client.requests[2]['reset'])


def test_rows_over_the_step_limit_cut_the_chunk():
    # 5 cm per row: the first row already exceeds the 4 cm first-step limit.
    policy, sides = make_policy(client=Client(step=0.05))
    steps, _, _ = policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    assert steps == []


def test_no_steps_until_cameras_and_tf_are_in():
    policy, sides = make_policy()
    assert policy.predict({'lc': IMAGE}, state_vector(sides))[0] == []
    state = state_vector(sides)
    del state['ee.right.x']
    assert policy.predict({'lc': IMAGE, 'rc': IMAGE}, state)[0] == []
    assert policy.client.requests == []


def test_server_with_another_layout_is_refused():
    class Other(Client):
        def metadata(self):
            return {'state_dim': 14, 'action_dim': 14}

    sides = make_sides()
    policy = Airoa0Policy(Airoa0Config(sides=sides), action_keys(sides), 8, client=Other())
    with pytest.raises(RuntimeError):
        policy.connect()


class Yubi16Client:
    """Stand-in yubi16 server: per row the right hand steps 1 cm along its x and yaws 0.05 rad."""

    def __init__(self):
        self.requests = []

    def metadata(self):
        return {'state_dim': 9, 'action_dim': 16}

    def infer(self, arrays):
        self.requests.append(arrays)
        still = pose7(np.eye(4))
        step = pose7(transform([0.01, 0.0, 0.0], Rotation.from_euler('z', 0.05).as_matrix()))
        return {'actions': [np.concatenate([still, step, [0.6, 0.3]]).tolist()] * 8}


def test_yubi16_state_is_xyz_quaternion_with_positive_w():
    policy, sides = make_policy(client=Yubi16Client(), layout='yubi16', finger_lead_rows=0)
    state = state_vector(sides)
    # Right hand turned 200 deg about z: the plain quaternion has w < 0.
    state.update(zip(sides['right'].ee_keys(), [0.4, -0.2, 0.1, 0.0, 0.0, np.radians(200.0)]))
    policy.predict({'lc': IMAGE, 'rc': IMAGE}, state)
    sent = policy.client.requests[0]['state']
    left = transform_from_pose(LEFT_EE) @ TIP
    right = transform_from_pose([0.4, -0.2, 0.1, 0.0, 0.0, np.radians(200.0)]) @ TIP
    assert sent.shape == (9,) and sent[6] >= 0.0
    assert np.allclose(from_pose7(sent[:7]), invert(left) @ right, atol=1e-6)
    assert np.allclose(sent[7:], [0.7, 0.6])


def test_yubi16_rows_chain_in_the_hand_frame():
    policy, sides = make_policy(client=Yubi16Client(), layout='yubi16', finger_lead_rows=0)
    steps, _, _ = policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    assert len(steps) == 8
    # Reference integration (yubi-real2sim rel2abs): p += R(q) dp; q = q * dq.
    pos = (transform_from_pose(RIGHT_EE) @ TIP)[:3, 3].copy()
    rot = Rotation.from_rotvec(RIGHT_EE[3:])
    for step in steps:
        pos = pos + rot.apply([0.01, 0.0, 0.0])
        rot = rot * Rotation.from_euler('z', 0.05)
        tip = tip_of(step, sides['right'])
        assert np.allclose(tip[:3, 3], pos, atol=1e-9)
        assert np.allclose(tip[:3, :3], rot.as_matrix(), atol=1e-9)
    assert np.allclose([steps[-1][k] for k in sides['left'].ee_keys()], LEFT_EE)
    assert steps[0]['lf'] == pytest.approx(0.6) and steps[0]['rf'] == pytest.approx(0.3)


def test_yubi16_refuses_an_a0_server():
    sides = make_sides()
    policy = Airoa0Policy(Airoa0Config(sides=sides, layout='yubi16'), action_keys(sides), 8,
                          client=Client())
    with pytest.raises(RuntimeError):
        policy.connect()


def test_each_request_gets_a_new_seed():
    policy, sides = make_policy(seed=7)
    for _ in range(3):
        policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    assert [int(r['seed']) for r in policy.client.requests] == [7, 8, 9]


def test_rows_below_the_floor_are_raised():
    from sobits_vla_deploy import airoa0_policy as ap
    policy = ap.Airoa0Policy.__new__(ap.Airoa0Policy)
    policy.cfg = type('C', (), {'floor_z_m': 0.02})()
    pose = np.eye(4)
    pose[2, 3] = 0.05
    assert policy._above_floor(pose) is pose
    # pitched 90 deg down: the pad tips are PAD_TIP_X below the ee link
    down = pose.copy()
    down[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
    raised = policy._above_floor(down)
    assert abs(raised[2, 3] - (0.02 + ap.PAD_TIP_X)) < 1e-9
    assert np.allclose(raised[:3, :3], down[:3, :3])


def test_finger_offset_shifts_state_and_command():
    client = Yubi16Client()
    policy, sides = make_policy(
        client=client, layout='yubi16', finger_lead_rows=0, finger_offset_rad=-0.1)
    steps, _, _ = policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    # joints 0.7 / 0.6 reach the policy as 0.8 / 0.7; its openings go out 0.1 lower, never below 0
    assert np.allclose(client.requests[0]['state'][7:], [0.8, 0.7])
    assert abs(steps[0][sides['left'].finger] - 0.5) < 1e-6
    assert abs(steps[0][sides['right'].finger] - 0.2) < 1e-6


def test_default_adds_no_rows():
    policy, sides = make_policy()
    assert not policy.cfg.hold_last_row and not policy.cfg.seed_first_row
    for _ in range(2):
        steps, _, _ = policy.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
        assert len(steps) == 8


def test_hold_last_row_appends_a_copy_of_the_last_row():
    plain, sides = make_policy()
    held, _ = make_policy(hold_last_row=True)
    want, _, _ = plain.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    got, _, _ = held.predict({'lc': IMAGE, 'rc': IMAGE}, state_vector(sides))
    assert len(got) == 9 and got[:8] == want and got[8] == want[7] and got[8] is not got[7]


def test_seed_first_row_only_on_the_first_chunk_after_a_reset():
    plain, sides = make_policy()
    seeded, _ = make_policy(seed_first_row=True)
    obs, state = {'lc': IMAGE, 'rc': IMAGE}, state_vector(sides)
    want, _, _ = plain.predict(obs, state)
    got, _, _ = seeded.predict(obs, state)
    assert len(got) == 9 and got[1:] == want
    # The seed sits at the measured ee poses and fingers.
    for side, ee in (('left', LEFT_EE), ('right', RIGHT_EE)):
        assert np.allclose([got[0][k] for k in sides[side].ee_keys()], ee, atol=1e-9)
    assert got[0]['lf'] == 0.7 and got[0]['rf'] == 0.6
    assert len(seeded.predict(obs, state)[0]) == 8
    seeded.reset()
    assert len(seeded.predict(obs, state)[0]) == 9


def _request_ticks(steps_fn, chunks, multiplier=5):
    """Return the ticks a sync client asks at: the pop that empties the queue (reply instant)."""
    from collections import deque
    from sobits_vla_deploy.action_interpolator import ActionInterpolator
    interp, queue, asks = ActionInterpolator(multiplier), deque(steps_fn(0)), [0]
    for tick in range(1, 2000):
        if interp.needs_new_action():
            interp.add(queue.popleft())
            if not queue:
                asks.append(tick)
                if len(asks) > chunks:
                    return asks
                queue.extend(steps_fn(len(asks) - 1))
        interp.get()
    return asks


def test_request_ticks_over_three_chunks():
    rows = [{'a': float(k)} for k in range(1, 17)]
    plain = _request_ticks(lambda i: list(rows), 3)
    # Default: row 1 after the reset takes 1 tick; each request comes as the last row starts.
    assert np.diff(plain).tolist() == [2 + 14 * 5, 16 * 5, 16 * 5]
    both = _request_ticks(lambda i: ([{'a': 0.0}] if i == 0 else []) + rows + [dict(rows[-1])], 3)
    # Seed + hold: each request after the 16 rows have run 5 ticks each (the copy holds).
    assert np.diff(both).tolist() == [2 + 16 * 5, 17 * 5, 17 * 5]
