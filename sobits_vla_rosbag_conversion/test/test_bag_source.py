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

"""bag_source_required: a config for one recorded set refuses to run without its location."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

from sobits_vla_rosbag_conversion.conversion_node import RosbagConversionNode

_PKG = Path(__file__).resolve().parents[1]


def _params(required, directory='', meta=''):
    return SimpleNamespace(bag_source_required=required, rosbag_directory=directory,
                           recorded_bags_meta_file=meta)


def test_node_refuses_an_empty_source_when_required():
    with pytest.raises(ValueError, match='rosbag_directory'):
        RosbagConversionNode._check_bag_source(_params(True))
    RosbagConversionNode._check_bag_source(_params(True, directory='/bags/set'))
    RosbagConversionNode._check_bag_source(_params(True, meta='/bags/set/meta.yaml'))
    RosbagConversionNode._check_bag_source(_params(False))


def _launch(**args):
    """Run the launch's OpaqueFunction body with its declared defaults plus args."""
    pytest.importorskip('launch')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    spec = importlib.util.spec_from_file_location(
        'rosbag_conversion_launch', _PKG / 'launch' / 'rosbag_conversion.launch.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    for e in mod.generate_launch_description().entities:
        if isinstance(e, DeclareLaunchArgument) and e.default_value is not None:
            ctx.launch_configurations[e.name] = perform_substitutions(ctx, e.default_value)
    ctx.launch_configurations.update(args)
    try:
        return mod.generate_launch_description_impl(ctx)
    except Exception as e:  # noqa: B902 - only a missing ROS install is skipped
        if type(e).__name__ == 'PackageNotFoundError':
            pytest.skip('sobits_vla_rosbag_conversion / _collection not installed')
        raise


def test_launch_refuses_the_config_without_its_recordings(tmp_path):
    # An experiment config (layered on the package default) that names no machine path.
    cfg = tmp_path / 'conversion_config_exp.yaml'
    cfg.write_text('extends: conversion_config_sobit_home\n/**:\n  ros__parameters:\n'
                   '    rosbag_directory: ""\n    bag_source_required: true\n')
    with pytest.raises(RuntimeError, match='rosbag_directory:='):
        _launch(config_file=str(cfg))


def test_launch_takes_the_recordings_as_arguments(tmp_path):
    cfg = tmp_path / 'conversion_config_exp.yaml'
    cfg.write_text('extends: conversion_config_sobit_home\n/**:\n  ros__parameters:\n'
                   '    bag_source_required: true\n')
    nodes = _launch(config_file=str(cfg), rosbag_directory=str(tmp_path))
    assert len(nodes) == 1
