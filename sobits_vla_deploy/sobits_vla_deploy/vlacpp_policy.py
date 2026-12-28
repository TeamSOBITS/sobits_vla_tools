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

"""
vla.cpp backend: a LeRobot policy whose network forward runs in `vla-server` (ggml, GGUF).

Only the forward leaves LeRobot. The checkpoint's own pre/postprocessors still tokenize,
normalize and compose relative actions, so the GGUF must carry identity stats
(`vla_vlacpp export`), and chunks and RTC prefixes stay in the same model space.
"""

from __future__ import annotations

import os
from typing import Any, Dict, Iterator, Optional

import numpy as np
from sobits_vla_common.policy_registry import get_entry
from sobits_vla_deploy.policy_loader import PolicyLoader
from sobits_vla_deploy.vlacpp_client import VlaCppClient
import torch

# policy id -> LeRobot method that resizes, pads and masks the camera views.
IMAGE_METHODS = {'smolvla': 'prepare_images', 'pi0': '_preprocess_images',
                 'pi05': '_preprocess_images'}
# Loading pi0's 7 GB from a cold disk takes a while; the server binds when it is ready.
SERVER_START_S = 120.0
TOKENS, TOKEN_MASK = 'observation.language.tokens', 'observation.language.attention_mask'


def supported_policy_id(policy_class_path: str) -> str:
    """Registry id of a policy class this backend can serve, else RuntimeError."""
    policy_id = get_entry(policy_class_path).policy_id
    if policy_id not in IMAGE_METHODS:
        raise RuntimeError('model.vlacpp serves {}, not {!r}: use the lerobot backend.'.format(
            sorted(IMAGE_METHODS), policy_id))
    return policy_id


class VlaCppPolicy:
    """The part of a LeRobot policy that InferenceEngine and PolicyLoader touch."""

    def __init__(self, policy_cls: Any, policy_id: str, config: Any, client: Any) -> None:
        self.config = config
        self.client = client
        self._image_method = getattr(policy_cls, IMAGE_METHODS[policy_id])
        self._weight = torch.zeros(1)
        self.action_dim = int(config.output_features['action'].shape[0])

    def parameters(self) -> Iterator[torch.Tensor]:
        """One CPU float32 tensor: callers read the model's device and dtype from it."""
        yield self._weight

    def reset(self) -> None:
        """Nothing to clear: the server keeps no episode state."""

    def init_rtc_processor(self) -> None:
        """Nothing to build: the guidance runs in the server, set per request."""

    def request(self, batch: Dict[str, Any]) -> Dict[str, Any]:
        """Turn a preprocessed LeRobot batch into the server's images, tokens and state."""
        # LeRobot's own method, on this object's config: views match training bit for bit.
        views, masks = self._image_method(self, batch)
        images = [((v[0] + 1.0) / 2.0).permute(1, 2, 0).float().cpu().numpy()
                  for v, m in zip(views, masks) if bool(m[0])]
        state = batch['observation.state']
        state = (state[:, -1] if state.ndim > 2 else state)[0].float().cpu().numpy()
        padded = np.zeros(int(self.config.max_state_dim), np.float32)
        padded[:len(state)] = state
        tokens = batch[TOKENS][0][batch[TOKEN_MASK][0].bool()]
        return {'images': images, 'lang_tokens': tokens.tolist(), 'state': padded}

    def _rtc(self, prefix: Any, inference_delay: Optional[int]) -> Optional[Dict[str, Any]]:
        cfg = getattr(self.config, 'rtc_config', None)
        if prefix is None or cfg is None or not cfg.enabled:
            return None
        prefix = np.asarray(prefix.detach().float().cpu())
        prefix = prefix[0] if prefix.ndim == 3 else prefix
        chunk = int(self.config.chunk_size)
        if not len(prefix):
            return None
        padded = np.zeros((min(len(prefix), chunk), int(self.config.max_action_dim)), np.float32)
        padded[:, :prefix.shape[1]] = prefix[:chunk]
        return {'prev_chunk': padded, 'inference_delay': min(int(inference_delay or 0), chunk),
                'execution_horizon': min(int(cfg.execution_horizon), chunk),
                'max_guidance_weight': cfg.max_guidance_weight,
                'schedule': cfg.prefix_attention_schedule.name}

    def predict_action_chunk(self, batch: Dict[str, Any], inference_delay: Optional[int] = None,
                             prev_chunk_left_over: Any = None, noise: Any = None) -> torch.Tensor:
        """[1, chunk_size, action_dim] in model space, like the LeRobot policy it stands for."""
        chunk = self._predict(**self.request(batch), noise=noise,
                              rtc=self._rtc(prev_chunk_left_over, inference_delay))
        return torch.from_numpy(chunk).unsqueeze(0)

    def _predict(self, **inputs: Any) -> np.ndarray:
        """[chunk_size, action_dim] without the padding; refuse another model's chunk shape."""
        chunk = self.client.predict(**inputs)
        expected = (int(self.config.chunk_size), int(self.config.max_action_dim))
        if chunk.shape != expected:
            raise RuntimeError('vla-server runs another model: it sends {} chunks, the '
                               'checkpoint makes {}'.format(chunk.shape, expected))
        return chunk[:, :self.action_dim].copy()

    def verify(self, probe_file: str, tolerance: float, model_repo_id: str) -> float:
        """
        Replay the recorded LeRobot prediction; refuse a server that answers differently.

        The wire carries no model name: a wrong GGUF, or one with baked-in stats, would
        otherwise send plausible, wrong joint targets. The median is compared: a finger closing one
        step later is a full-range error that one grey level of image noise causes in LeRobot
        too. Medians measured: right model <= 0.007, other noise >= 0.02, wrong model >= 0.08.
        """
        with np.load(probe_file) as probe:
            if str(probe['repo_id']) != model_repo_id:
                raise RuntimeError('model.vlacpp.probe_file was recorded for {!r}, not {!r}'
                                   .format(str(probe['repo_id']), model_repo_id))
            chunk = self._predict(images=list(probe['images']), lang_tokens=probe['lang_tokens'],
                                  state=probe['state'], noise=probe['noise'])
            error = float(np.median(np.abs(chunk - probe['expected'])))
        if error > tolerance:
            raise RuntimeError('vla-server does not reproduce {!r}: median action error {:.3g} > '
                               '{:.3g} (normalized)'.format(model_repo_id, error, tolerance))
        return error


class VlaCppLoader(PolicyLoader):
    """PolicyLoader that builds the config and processors only; no weights are loaded."""

    def __init__(self, vlacpp: Any, **kwargs: Any) -> None:
        """`vlacpp` is the node's `model.vlacpp` parameter group."""
        super().__init__(**kwargs)
        # Only the small image resize is left on the CPU: more threads gain nothing and wait for
        # each other on a busy PC (pi0.5 at load 44: 245 -> 106 ms).
        torch.set_num_threads(1)
        self.policy_id = supported_policy_id(self.policy_class_path)
        self.probe_file = os.path.expanduser(str(vlacpp.probe_file))
        self.probe_tol = float(vlacpp.probe_tol)
        self.client = VlaCppClient(str(vlacpp.server_url), float(vlacpp.timeout_s))

    def _create_policy(self, policy_cls: Any, cfg: Optional[Any]) -> VlaCppPolicy:
        config = self._build_cfg_from_repo_json(policy_cls)
        if config is None:
            raise RuntimeError(f'No usable config.json in {self.model_repo_id!r}.')
        self.client.wait_ready(SERVER_START_S)
        policy = VlaCppPolicy(policy_cls, self.policy_id, config, self.client)
        if self.probe_file:
            error = policy.verify(self.probe_file, self.probe_tol, self.model_repo_id)
            self.log_info('vla-server reproduces the checkpoint: median action error '
                          f'{error:.2g}.')
        else:
            self.log_warn('model.vlacpp.probe_file is empty: nothing checks that vla-server runs '
                          'this checkpoint. Record one with `vla_vlacpp record`.')
        return policy
