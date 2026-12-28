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

"""vla.cpp backend against a stand-in vla-server on a local socket (no lerobot, no weights)."""

import os
import sys
import threading
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

torch = pytest.importorskip('torch')
zmq = pytest.importorskip('zmq')

from sobits_vla_deploy.vlacpp_client import (  # noqa: E402
    _build_messages, VlaCppClient, VlaCppError,
)
from sobits_vla_deploy.vlacpp_policy import (  # noqa: E402
    supported_policy_id, TOKEN_MASK, TOKENS, VlaCppPolicy,
)

CHUNK, MAX_DIM, DIM = 6, 8, 3
MESSAGES = _build_messages()


class Server:
    """Answers each request with `reply(request) -> dict` of PredictResponse fields."""

    def __init__(self, reply):
        self.requests, self.reply = [], reply
        self.socket = zmq.Context.instance().socket(zmq.ROUTER)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.url = f'tcp://127.0.0.1:{self.socket.bind_to_random_port("tcp://127.0.0.1")}'
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop.is_set():
            if not self.socket.poll(20):
                continue
            *envelope, body = self.socket.recv_multipart()
            request = MESSAGES['PredictRequest'].FromString(body)
            self.requests.append(request)
            fields = self.reply(request)
            if fields is not None:
                fields = {'request_id': request.request_id, **fields}
                reply = MESSAGES['PredictResponse'](**fields)
                self.socket.send_multipart([*envelope, reply.SerializeToString()])
        self.socket.close(0)

    def close(self):
        self.stop.set()
        self.thread.join(2)


def ramp(request):
    values = np.arange(CHUNK * MAX_DIM, dtype=np.float32)
    return {'action_chunk': values.tolist(), 'chunk_size': CHUNK, 'action_dim': MAX_DIM}


@pytest.fixture
def serve():
    opened = []

    def start(reply=ramp, timeout_s=2.0):
        server = Server(reply)
        client = VlaCppClient(server.url, timeout_s)
        opened.extend([client, server])
        return server, client

    yield start
    for item in opened:
        item.close()


class PolicyClass:
    """Two views in LeRobot's [-1, 1]; the second is a masked, missing camera."""

    def prepare_images(self, batch):
        view = torch.zeros(1, 3, 4, 4)
        view[:, 0] = 1.0
        return [view, -torch.ones(1, 3, 4, 4)], [torch.tensor([True]), torch.tensor([False])]


def make_policy(client, rtc=True):
    config = SimpleNamespace(
        output_features={'action': SimpleNamespace(shape=(DIM,))}, max_state_dim=MAX_DIM,
        max_action_dim=MAX_DIM, chunk_size=CHUNK,
        rtc_config=SimpleNamespace(
            enabled=rtc, execution_horizon=10, max_guidance_weight=5.0,
            prefix_attention_schedule=SimpleNamespace(name='EXP')))
    return VlaCppPolicy(PolicyClass, 'smolvla', config, client)


def make_batch():
    return {'observation.state': torch.tensor([[0.1, 0.2, 0.3]]),
            TOKENS: torch.tensor([[5, 6, 7, 0, 0]]),
            TOKEN_MASK: torch.tensor([[1, 1, 1, 0, 0]])}


def test_request_carries_what_the_model_expects(serve):
    server, client = serve()
    chunk = make_policy(client).predict_action_chunk(make_batch())
    request = server.requests[0]
    assert list(request.lang_tokens) == [5, 6, 7]
    np.testing.assert_allclose(request.state, [0.1, 0.2, 0.3] + [0.0] * 5, atol=1e-6)
    assert len(request.images) == 1
    pixels = np.frombuffer(request.images[0].data, np.float32).reshape(4, 4, 3)
    np.testing.assert_allclose(pixels[0, 0], [1.0, 0.5, 0.5])
    assert not request.HasField('rtc')
    assert chunk.shape == (1, CHUNK, DIM)
    np.testing.assert_allclose(chunk[0, 1], [8.0, 9.0, 10.0])


def test_rtc_prefix_is_padded_and_clamped_to_the_chunk(serve):
    server, client = serve()
    prefix = torch.ones(1, CHUNK + 2, DIM)
    make_policy(client).predict_action_chunk(
        make_batch(), inference_delay=CHUNK + 4, prev_chunk_left_over=prefix)
    rtc = server.requests[0].rtc
    sent = np.array(rtc.prev_chunk).reshape(-1, MAX_DIM)
    assert sent.shape == (CHUNK, MAX_DIM)
    assert (sent[:, :DIM] == 1).all() and (sent[:, DIM:] == 0).all()
    assert (rtc.inference_delay, rtc.execution_horizon, rtc.schedule) == (CHUNK, CHUNK, 1)


def test_no_guidance_when_rtc_is_off_or_the_prefix_is_empty(serve):
    server, client = serve()
    make_policy(client, rtc=False).predict_action_chunk(
        make_batch(), inference_delay=1, prev_chunk_left_over=torch.ones(2, DIM))
    make_policy(client).predict_action_chunk(
        make_batch(), inference_delay=1, prev_chunk_left_over=torch.ones(0, DIM))
    assert not any(request.HasField('rtc') for request in server.requests)


@pytest.mark.parametrize('fields, message', [
    ({'error': 'bad state'}, 'bad state'),
    ({'request_id': 999}, 'another request'),
    ({'chunk_size': CHUNK + 1}, 'values for a'),
    ({'action_chunk': [float('nan')] * (CHUNK * MAX_DIM)}, 'non-finite'),
])
def test_unusable_replies_raise(serve, fields, message):
    _, client = serve(lambda request: {**ramp(request), **fields})
    with pytest.raises(VlaCppError, match=message):
        make_policy(client).predict_action_chunk(make_batch())


def test_another_models_chunk_is_refused(serve):
    _, client = serve(lambda request: {
        'action_chunk': [0.0] * 8, 'chunk_size': 2, 'action_dim': 4})
    with pytest.raises(RuntimeError, match='another model'):
        make_policy(client).predict_action_chunk(make_batch())


def test_client_recovers_after_a_timeout(serve):
    silent = [True]
    _, client = serve(lambda request: None if silent.pop() else ramp(request), timeout_s=0.2)
    with pytest.raises(VlaCppError, match='did not answer'):
        make_policy(client).predict_action_chunk(make_batch())
    silent.append(False)
    assert make_policy(client).predict_action_chunk(make_batch()).shape == (1, CHUNK, DIM)


def test_wait_ready_needs_a_bound_server(serve):
    _, client = serve()
    client.wait_ready(2.0)
    absent = VlaCppClient('tcp://127.0.0.1:9', 0.1)
    with pytest.raises(VlaCppError, match='no vla-server'):
        absent.wait_ready(0.1)
    absent.close()


def test_launch_starts_the_server_only_for_a_gguf(tmp_path):
    launch = pytest.importorskip('launch')
    from sobits_vla_deploy import launch_helpers
    gguf, binary = tmp_path / 'm.gguf', tmp_path / 'vla-server'
    gguf.touch()
    context = launch.LaunchContext()
    context.launch_configurations.update(
        vlacpp_server='', vlacpp_probe='', vlacpp_gguf='', vlacpp_bin=str(binary))
    assert launch_helpers.vlacpp_server_actions(context) == []
    assert launch_helpers.vlacpp_overrides(context) == {}
    context.launch_configurations['vlacpp_gguf'] = str(gguf)
    with pytest.raises(RuntimeError, match='does not exist'):
        launch_helpers.vlacpp_server_actions(context)
    binary.touch()
    assert len(launch_helpers.vlacpp_server_actions(context)) == 1
    assert launch_helpers.vlacpp_overrides(context) == {
        'model.vlacpp.enabled': True, 'model.vlacpp.server_url': 'tcp://127.0.0.1:5555'}


def write_probe(path, offset=0.0):
    expected = np.arange(CHUNK * MAX_DIM, dtype=np.float32).reshape(CHUNK, MAX_DIM)[:, :DIM]
    np.savez(path, repo_id='org/model', images=np.zeros((1, 4, 4, 3), np.float32),
             lang_tokens=[1, 2], state=np.zeros(MAX_DIM, np.float32),
             noise=np.zeros((CHUNK, MAX_DIM), np.float32), expected=expected + offset)
    return str(path)


def test_probe_accepts_the_same_model_and_refuses_others(serve, tmp_path):
    _, client = serve()
    policy = make_policy(client)
    assert policy.verify(write_probe(tmp_path / 'ok.npz'), 0.05, 'org/model') == 0.0
    flipped = np.zeros((CHUNK, DIM), np.float32)
    flipped[2, 1] = 0.8
    assert policy.verify(write_probe(tmp_path / 'flip.npz', flipped), 0.05, 'org/model') < 0.05
    with pytest.raises(RuntimeError, match='does not reproduce'):
        policy.verify(write_probe(tmp_path / 'off.npz', 0.2), 0.05, 'org/model')
    with pytest.raises(RuntimeError, match='recorded for'):
        policy.verify(write_probe(tmp_path / 'ok.npz'), 0.05, 'org/other')


def test_only_the_verified_families_are_served():
    assert supported_policy_id(
        'lerobot.policies.smolvla.modeling_smolvla.SmolVLAPolicy') == 'smolvla'
    with pytest.raises(RuntimeError, match='lerobot backend'):
        supported_policy_id('lerobot.policies.act.modeling_act.ACTPolicy')


def test_exported_stats_are_the_identity():
    pytest.importorskip('lerobot')
    from sobits_vla_deploy.vlacpp_tools import identity_config, identity_stats
    config = {'type': 'pi05', 'normalization_mapping': {'ACTION': 'MEAN_STD'},
              'input_features': {'observation.state': {'shape': [4]}},
              'output_features': {'action': {'shape': [3]}}}
    assert identity_config(config)['normalization_mapping']['ACTION'] == 'QUANTILES'
    assert identity_config({**config, 'type': 'pi0'})['normalization_mapping'][
        'ACTION'] == 'IDENTITY'
    stats = identity_stats(config)['action']
    q01, q99, x = np.array(stats['q01']), np.array(stats['q99']), np.array([-0.4, 0.0, 1.3])
    np.testing.assert_allclose((x + 1.0) / 2.0 * (q99 - q01) + q01, x)
