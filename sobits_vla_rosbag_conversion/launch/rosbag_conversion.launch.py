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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sobits_vla_common import layered_config
from sobits_vla_common.launch.utils import (
    config_declares, default_pixi_manifest, pixi_launch_arguments, pixi_prefix,
    resolve_pixi_env,
)

# Conversion imports pandas/scipy/rosbags/torch -> shared pixi env;
# only the accelerator varies, GPU by default. Override with enable_gpu:=false
_DEFAULT_PIXI_MANIFEST = default_pixi_manifest()


# refactor-exempt: launch description, declarative
def generate_launch_description_impl(context, *args, **kwargs):
    collection_share = get_package_share_directory('sobits_vla_rosbag_collection')

    # Configuration File — robot name selects conversion_config_<robot>.yaml
    config_file = LaunchConfiguration('config_file').perform(context)
    robot = LaunchConfiguration('robot').perform(context)
    if not config_file:
        config_file = (
            f'conversion_config_{robot}.yaml' if robot
            else 'conversion_config.yaml'
        )
    # A stem or file name lives in config/, a path is used as given; layered files are merged.
    config_file = layered_config.resolve(
        os.path.expanduser(config_file), 'sobits_vla_rosbag_conversion')

    rosbag_directory = LaunchConfiguration('rosbag_directory').perform(context)
    recorded_bags_meta_file = LaunchConfiguration(
        'recorded_bags_meta_file'
    ).perform(context)
    dataset_name = LaunchConfiguration('dataset_name').perform(context)
    vcodec = LaunchConfiguration('vcodec').perform(context)
    overwrite = (
        LaunchConfiguration('overwrite').perform(context).lower() == 'true'
    )
    # Empty = config owns the value; only an explicit arg overrides.
    push_to_hub_raw = LaunchConfiguration('push_to_hub').perform(context).strip()

    # Track CLI-passed values; only CLI-set ones may enter override_params below,
    # since it's appended after config_file and would silently override config values.
    rosbag_directory_from_cli = bool(rosbag_directory)
    meta_file_from_cli = bool(recorded_bags_meta_file)

    # A config with bag_source_required: true has no default: the default rosbags/ root
    # would mix in every other recorded set under it.
    if config_declares(config_file, 'bag_source_required') and not (
        rosbag_directory_from_cli or meta_file_from_cli
        or config_declares(config_file, 'rosbag_directory')
        or config_declares(config_file, 'recorded_bags_meta_file')
    ):
        raise RuntimeError(
            f'{os.path.basename(config_file)} needs its recordings: pass '
            'rosbag_directory:=<dir> (its recorded_bags_meta.yaml is read) or '
            'recorded_bags_meta_file:=<meta yaml>'
        )

    # Default: src-tree sobits_vla_rosbag_collection/rosbags/. --symlink-install resolves
    # realpath into the source tree; copy installs don't, so also walk up looking for src/.
    if not rosbag_directory:
        src_file = os.path.realpath(__file__)
        candidate = os.path.dirname(src_file)
        import glob as _glob
        for _ in range(8):
            sibling = os.path.join(
                candidate, 'sobits_vla_rosbag_collection', 'rosbags'
            )
            if os.path.isdir(sibling):
                rosbag_directory = sibling
                break
            src_root = os.path.join(candidate, 'src')
            if os.path.isdir(src_root):
                hits = (
                    _glob.glob(os.path.join(
                        src_root, 'sobits_vla_rosbag_collection', 'rosbags'))
                    + _glob.glob(os.path.join(
                        src_root, '*', 'sobits_vla_rosbag_collection', 'rosbags'))
                )
                if hits:
                    rosbag_directory = hits[0]
                    break
            candidate = os.path.dirname(candidate)
        if not rosbag_directory:
            rosbag_directory = os.path.join(collection_share, 'rosbags')

    if not recorded_bags_meta_file:
        recorded_bags_meta_file = os.path.join(
            rosbag_directory, 'recorded_bags_meta.yaml'
        )

    parameters = [config_file]

    # override_params is appended AFTER config_file, so it wins over the config.
    # Only pass the computed rosbag_directory default if config doesn't declare one.
    config_declares_rosbag_dir = config_declares(config_file, 'rosbag_directory')
    config_declares_meta_file = config_declares(
        config_file, 'recorded_bags_meta_file'
    )

    override_params = {}
    if rosbag_directory and (
        rosbag_directory_from_cli or not config_declares_rosbag_dir
    ):
        override_params['rosbag_directory'] = rosbag_directory
    if recorded_bags_meta_file and (
        meta_file_from_cli
        or not (config_declares_meta_file or config_declares_rosbag_dir)
    ):
        override_params['recorded_bags_meta_file'] = recorded_bags_meta_file
    if dataset_name:
        override_params['dataset_name'] = dataset_name
    if vcodec:
        override_params['vcodec'] = vcodec
    override_params['overwrite'] = overwrite
    if push_to_hub_raw:
        override_params['push_to_hub'] = push_to_hub_raw.lower() == 'true'

    if override_params:
        parameters.append(override_params)

    prefix = pixi_prefix(
        resolve_pixi_env(context),
        LaunchConfiguration('pixi_manifest').perform(context),
    )

    rosbag_conversion_node = Node(
        package='sobits_vla_rosbag_conversion',
        executable='ros2bag_to_lerobotdataset',
        name='rosbag_conversion_node',
        output='screen',
        # A pty keeps rcutils/Python line-buffered; launch relays complete lines only,
        # so progress bars become periodic lines (sobits_vla_rosbag_conversion.progress).
        emulate_tty=True,
        additional_env={'SOBITS_VLA_PROGRESS': 'lines'},
        prefix=prefix or None,
        parameters=parameters,
    )

    return [rosbag_conversion_node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot',
                default_value='',
                description=(
                    'Robot name — selects conversion_config_<robot>.yaml '
                    '(e.g. sobit_home).'
                ),
            ),
            DeclareLaunchArgument(
                'config_file',
                default_value='',
                description=(
                    'Explicit config file path or name (overrides robot). '
                    'Defaults to conversion_config_<robot>.yaml '
                    'or conversion_config.yaml.'
                ),
            ),
            DeclareLaunchArgument(
                'rosbag_directory',
                default_value='',
                description=(
                    'Path to the rosbags directory (required by configs with '
                    'bag_source_required).'
                ),
            ),
            DeclareLaunchArgument(
                'recorded_bags_meta_file',
                default_value='',
                description='Path to the recorded_bags_meta.yaml file.',
            ),
            DeclareLaunchArgument(
                'dataset_name',
                default_value='',
                description='Dataset name.',
            ),
            DeclareLaunchArgument(
                'vcodec',
                default_value='',
                description=(
                    'Video codec override (e.g., auto, h264, av1). '
                    'Uses config value when empty.'
                ),
            ),
            DeclareLaunchArgument(
                'push_to_hub',
                default_value='',
                description=(
                    'Override push_to_hub: true/false. Empty (default) uses '
                    'the config value — set false for scratch conversions.'
                ),
            ),
            DeclareLaunchArgument(
                'overwrite',
                default_value='false',
                description='Delete existing output dataset before converting.',
            ),
            *pixi_launch_arguments(_DEFAULT_PIXI_MANIFEST),
            OpaqueFunction(function=generate_launch_description_impl),
        ]
    )
