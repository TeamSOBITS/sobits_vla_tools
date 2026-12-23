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
Layered YAML configs: an override file names its base with a top-level ``extends``.

``extends: deploy_config_sobit_home`` (a stem in the package's config/) or a path relative to the
override file. Mappings merge key by key, anything else replaces the base value, and the value
``__unset__`` removes a base key. Each layer's relative file references (strings ending in a
config/description suffix that exist next to that layer) become absolute, so the merged file can
live anywhere. ``resolve`` returns a plain path every existing consumer can read unchanged.
"""

import copy
import hashlib
import os
from typing import Any, Dict, List, Optional

import yaml

EXTENDS = 'extends'
UNSET = '__unset__'
FILE_SUFFIXES = ('.yaml', '.yml', '.json', '.urdf', '.xacro', '.xml', '.srdf')


def package_config_dir(package: str) -> str:
    """Return <share>/config of an ament package."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory(package), 'config')


def locate(ref: str, package: str = '', base_dir: str = '', config_dir: str = '') -> str:
    """
    Turn a config reference into a file path.

    A bare stem (no '/', '.yaml' optional) lives in the package's config/; anything with a '/' is
    a path, relative to *base_dir* when not absolute.
    """
    ref = ref.strip()
    if not ref:
        raise ValueError('empty config reference')
    if os.path.isabs(ref):
        return ref
    if '/' in ref:
        return os.path.normpath(os.path.join(base_dir or os.getcwd(), ref))
    name = ref if ref.endswith(('.yaml', '.yml')) else ref + '.yaml'
    for d in (config_dir or (package_config_dir(package) if package else ''), base_dir):
        if d and os.path.isfile(os.path.join(d, name)):
            return os.path.join(d, name)
    raise FileNotFoundError(
        f'config {ref!r}: not in {config_dir or package or "(no package)"} config/ '
        f'nor next to {base_dir or "(none)"}')


def _absolutize(node: Any, base_dir: str) -> Any:
    if isinstance(node, dict):
        return {k: _absolutize(v, base_dir) for k, v in node.items()}
    if isinstance(node, list):
        return [_absolutize(v, base_dir) for v in node]
    if (isinstance(node, str) and node.endswith(FILE_SUFFIXES) and '://' not in node
            and not os.path.isabs(node) and os.path.isfile(os.path.join(base_dir, node))):
        return os.path.normpath(os.path.join(base_dir, node))
    return node


def merge(base: Any, over: Any) -> Any:
    """Deep-merge *over* onto *base*: mappings key by key, ``__unset__`` deletes, rest replaces."""
    if isinstance(base, dict) and isinstance(over, dict):
        out = dict(base)
        for k, v in over.items():
            if v == UNSET:
                out.pop(k, None)
            elif k in out:
                out[k] = merge(out[k], v)
            else:
                out[k] = _strip_unset(v)
        return out
    return _strip_unset(copy.deepcopy(over))


def _strip_unset(node: Any) -> Any:
    if isinstance(node, dict):
        return {k: _strip_unset(v) for k, v in node.items() if v != UNSET}
    return node


def load(path: str, package: str = '', config_dir: str = '',
         _chain: Optional[List[str]] = None) -> Dict[str, Any]:
    """Load *path* with its ``extends`` chain merged (no ``extends`` key in the result)."""
    path = os.path.realpath(path)
    chain = (_chain or []) + [path]
    if path in (_chain or []):
        raise ValueError('config extends cycle: ' + ' -> '.join(chain))
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f'{path}: top level must be a mapping')
    here = os.path.dirname(path)
    parent = data.pop(EXTENDS, None)
    data = _absolutize(data, here)
    if not parent:
        return data
    base_path = locate(str(parent), package, here, config_dir)
    return merge(load(base_path, package, config_dir, chain), data)


def has_extends(path: str) -> bool:
    """Return True when the file's top level names a base."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    return isinstance(data, dict) and bool(data.get(EXTENDS))


def cache_dir() -> str:
    """Return the directory merged configs are written to."""
    root = os.environ.get('XDG_CACHE_HOME') or os.path.join(os.path.expanduser('~'), '.cache')
    return os.path.join(root, 'sobits_vla', 'configs')


def resolve(ref: str, package: str, config_dir: str = '', out_dir: str = '') -> str:
    """
    Return a readable path for a config reference.

    A file without ``extends`` is returned as is; a layered one is merged and written to
    ``<cache>/<stem>-<hash>.yaml`` (same content -> same file).
    """
    path = locate(ref, package, os.getcwd(), config_dir)
    if not has_extends(path):
        return path
    text = yaml.safe_dump(load(path, package, config_dir), sort_keys=False)
    stem = os.path.splitext(os.path.basename(path))[0]
    digest = hashlib.sha256((os.path.realpath(path) + text).encode()).hexdigest()[:10]
    out_dir = out_dir or cache_dir()
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f'{stem}-{digest}.yaml')
    with open(out, 'w') as f:
        f.write(f'# merged from {os.path.realpath(path)}\n' + text)
    return out
