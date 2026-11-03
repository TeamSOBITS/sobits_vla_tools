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

"""Tests for per-module LoRA rank/alpha (peft.rank_pattern / peft.alpha_pattern)."""

import importlib.util
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sobits_vla_training.config_builder import parse_lora_pattern  # noqa: E402

skip_no_lerobot = pytest.mark.skipif(
    importlib.util.find_spec('lerobot') is None or importlib.util.find_spec('peft') is None,
    reason='lerobot/peft not importable outside the pixi env.',
)

VLM_R16 = ['language_model\\..*=16']
TARGETS = '.*\\.(gemma_expert|language_model)\\..*\\.q_proj'


class TestParseLoraPattern:

    def test_empty_and_sentinel(self):
        assert parse_lora_pattern(None) == {}
        assert parse_lora_pattern([]) == {}
        assert parse_lora_pattern(['']) == {}

    def test_regex_with_equals_splits_on_last(self):
        assert parse_lora_pattern(['a=b\\..*=8', 'x=4']) == {'a=b\\..*': 8, 'x': 4}

    @pytest.mark.parametrize('bad', ['language_model', '=16', 'x=abc'])
    def test_bad_entry_raises(self, bad):
        with pytest.raises(ValueError):
            parse_lora_pattern([bad])


@skip_no_lerobot
class TestPatternReachesPeft:

    def _lora_ranks(self, params):
        import torch.nn as nn
        from peft import get_peft_model, LoraConfig
        from sobits_vla_training.config_builder import build_peft_config

        class Stack(nn.Module):
            def __init__(self):
                super().__init__()
                self.self_attn = nn.Module()
                self.self_attn.q_proj = nn.Linear(8, 8)

        model = nn.Module()
        model.language_model = nn.Module()
        model.language_model.layers = nn.ModuleList([Stack()])
        model.gemma_expert = nn.Module()
        model.gemma_expert.layers = nn.ModuleList([Stack()])
        wrapper = nn.Module()
        wrapper.model = model

        cfg, extra = build_peft_config(params)
        lora = LoraConfig(r=cfg.r, lora_alpha=cfg.lora_alpha,
                          target_modules=cfg.target_modules, **extra)
        peft_model = get_peft_model(wrapper, lora)
        return {n.split('.')[1]: (m.r['default'], m.scaling['default'])
                for n, m in peft_model.base_model.model.named_modules()
                if hasattr(m, 'lora_A') and n.endswith('q_proj')}

    def test_openpi_split(self):
        ranks = self._lora_ranks({
            'peft.method_type': 'LORA', 'peft.r': 32, 'peft.lora_alpha': 32,
            'peft.target_modules': TARGETS,
            'peft.rank_pattern': VLM_R16, 'peft.alpha_pattern': VLM_R16,
        })
        assert ranks == {'language_model': (16, 1.0), 'gemma_expert': (32, 1.0)}

    def test_no_pattern_keeps_shared_rank(self):
        ranks = self._lora_ranks({
            'peft.method_type': 'LORA', 'peft.r': 32, 'peft.lora_alpha': 32,
            'peft.target_modules': TARGETS, 'peft.rank_pattern': [''],
        })
        assert ranks == {'language_model': (32, 1.0), 'gemma_expert': (32, 1.0)}
