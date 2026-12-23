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

"""pi05_state_in_prompt=false: state-prompt step swapped for the pi0 newline step."""

import pytest

pytest.importorskip('lerobot')
torch = pytest.importorskip('torch')

from sobits_vla_common.lerobot_adapter import (  # noqa: E402
    batch_to_transition, Pi05PrepareStateTokenizerProcessorStep, Pi0NewLineProcessor,
    PolicyProcessorPipeline, transition_to_batch)
from sobits_vla_common.lerobot_compat import swap_pi05_state_prompt  # noqa: E402

TASK = 'Throw the tomato can into the trash bin'


def _pipeline(steps):
    return PolicyProcessorPipeline(steps=steps, to_transition=batch_to_transition,
                                   to_output=transition_to_batch)


def test_swap_gives_task_only_prompt():
    """State step becomes the newline step; prompt is task + newline."""
    pre = _pipeline([Pi05PrepareStateTokenizerProcessorStep()])
    assert swap_pi05_state_prompt(pre) is True
    assert [type(s) for s in pre.steps] == [Pi0NewLineProcessor]
    out = pre({'observation.state': torch.zeros(1, 20), 'task': [TASK]})
    assert out['task'] == [TASK + '\n']


def test_swap_is_noop_on_task_only_pipeline():
    """Resume from a task-only checkpoint: nothing to swap."""
    pre = _pipeline([Pi0NewLineProcessor()])
    assert swap_pi05_state_prompt(pre) is False


def test_swap_refuses_pipeline_without_either_step():
    """Unknown pipeline shape fails loudly."""
    with pytest.raises(RuntimeError, match='pi05_state_in_prompt'):
        swap_pi05_state_prompt(_pipeline([]))
