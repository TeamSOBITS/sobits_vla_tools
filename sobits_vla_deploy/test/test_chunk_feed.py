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

"""ChunkFeed payload: rows aligned to keys, meta carried along."""

import json

from sobits_vla_deploy.chunk_feed import chunk_payload, sent_payload


def test_payload_aligns_rows_to_sorted_keys_and_carries_meta():
    """Rows follow the sorted key list; stamp, skipped and meta pass through."""
    steps = [{'ee.right.x': 0.1, 'right_right_finger_joint': 0.7},
             {'ee.right.x': 0.2, 'right_right_finger_joint': 0.02}]
    d = json.loads(chunk_payload(steps, 123, 2, {'control_hz': 10.0, 'cameras': {'a': '/a'}}))
    assert d['keys'] == ['ee.right.x', 'right_right_finger_joint']
    assert d['rows'] == [[0.1, 0.7], [0.2, 0.02]]
    assert (d['stamp_ns'], d['skipped'], d['control_hz']) == (123, 2, 10.0)
    assert d['cameras'] == {'a': '/a'}


def test_a_key_missing_from_one_row_is_nan():
    """A key absent from a row is written as NaN."""
    d = json.loads(chunk_payload([{'a': 1.0}, {'b': 2.0}], 0, 0, {}))
    assert d['keys'] == ['a', 'b']
    assert d['rows'][0][1] != d['rows'][0][1]


def test_chunk_carries_state_and_merge_time():
    """The state the model saw and the merge instant ride along; non-finite state is dropped."""
    d = json.loads(chunk_payload([{'a': 1.0}], 10, 0, {}, {'s': 0.5, 'bad': float('nan')}, 25))
    assert d['state'] == {'s': 0.5}
    assert (d['stamp_ns'], d['merged_ns']) == (10, 25)


def test_sent_payload():
    """One control tick: sent values and measured joints."""
    d = json.loads(sent_payload(5, {'ee.r.x': 0.123456789, 'j': 1}, {'j': 0.9}))
    assert d == {'stamp_ns': 5, 'sent': {'ee.r.x': 0.123457, 'j': 1.0}, 'measured': {'j': 0.9}}
