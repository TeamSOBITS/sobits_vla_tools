#!/usr/bin/env python3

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
Conversion view of a bag dir: only the bags the scripted runner confirmed as saved.

Usage: python3 make_batch_meta.py <bag_dir> <view_dir> [first last]
Writes <view_dir>/recorded_bags_meta.yaml (the node's meta reduced to those bags) and one
relative symlink per bag (<view_dir>/<task dir>/<episode> -> the bag in <bag_dir>).
The converter takes every bag dir under a task dir, so it must be pointed at the view.
first/last (inclusive, 0-based) select saved bags by their order in the sidecar.
A dying collection node saves partial bags on its own; those are left out (reported).
"""
import json
import os
import sys

import yaml


def main():
    bag_dir, view = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])
    meta = yaml.safe_load(open(os.path.join(bag_dir, 'recorded_bags_meta.yaml')))
    saved = []
    for line in open(os.path.join(bag_dir, 'scripted_episodes.jsonl')):
        d = json.loads(line)
        if d.get('success') and d.get('bag') and d.get('saved', True):
            saved.append(d['bag'])
    if len(sys.argv) > 4:
        saved = saved[int(sys.argv[3]):int(sys.argv[4]) + 1]
    keep = set(saved)
    if os.path.exists(view) and os.listdir(view):
        sys.exit('view dir not empty: {}'.format(view))
    tasks = meta['recorded_bags']['tasks']
    dropped, kept = [], []
    for name in list(tasks):
        t = tasks[name]
        lst = t.get('episodes_list') or []
        dropped += [e for e in lst if e not in keep]
        t['episodes_list'] = [e for e in lst if e in keep]
        t['episodes'] = {k: v for k, v in (t.get('episodes') or {}).items() if k in keep}
        if not t['episodes_list']:
            del tasks[name]
            continue
        group = t.get('bag_path', t.get('bag_dir', name))
        assert not group.startswith('/'), group
        os.makedirs(os.path.join(view, group), exist_ok=True)
        for e in t['episodes_list']:
            src = os.path.join(bag_dir, group, e)
            assert os.path.isdir(src), src
            dst = os.path.join(view, group, e)
            os.symlink(os.path.relpath(src, os.path.dirname(dst)), dst)
            kept.append(e)
    missing = sorted(keep - set(kept))
    with open(os.path.join(view, 'recorded_bags_meta.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    print('kept {} bags {}, left out {} listed by the node {}, confirmed but missing {}'.format(
        len(kept), kept, len(dropped), dropped, missing))
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())
