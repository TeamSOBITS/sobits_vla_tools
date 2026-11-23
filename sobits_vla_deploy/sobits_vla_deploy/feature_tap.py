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
Policy feature tap for SAFE failure detection (Gu et al., arXiv 2506.09937).

A forward pre-hook on one policy submodule (default ``action_out_proj``, the
SmolVLA action-expert output head) keeps the input of its latest call. After
a chunk inference that is the expert's last-denoise-step hidden state; its
mean over the token axis is the per-inference feature SAFE probes.
"""

from typing import Any, Optional

import numpy as np


class FeatureTap:
    """Capture mean hidden features at the input of a named policy module."""

    def __init__(self, policy: Any, module_name: str = 'action_out_proj') -> None:
        self._last: Optional[np.ndarray] = None
        self.module_path = ''
        for name, mod in policy.named_modules():
            if name == module_name or name.endswith('.' + module_name):
                self.module_path = name
                self._handle = mod.register_forward_pre_hook(self._hook)
                break
        if not self.module_path:
            raise ValueError('no policy module named {!r}'.format(module_name))

    def _hook(self, _module: Any, args: Any) -> None:
        x = args[0].detach().float()
        self._last = x.reshape(-1, x.shape[-1]).mean(0).cpu().numpy()

    def pop(self) -> Optional[np.ndarray]:
        """Return the latest feature vector and clear it (one publish per inference)."""
        v, self._last = self._last, None
        return v

    def remove(self) -> None:
        """Detach the hook from the policy."""
        self._handle.remove()
