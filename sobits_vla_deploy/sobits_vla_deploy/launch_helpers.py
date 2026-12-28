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
Deploy-specific launch blocks shared across sobits_vla_deploy launch files.

Used by sobits_vla_deploy.launch.py and vla_experiment.launch.py -- both
bring up the deploy node against the same scene, and both optionally add a
real-hardware controller.
"""

import os

from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def world_reset_config_path(robot_name: str, scene: str = '') -> str:
    """
    Path to the world_reset config YAML for *robot_name*.

    Its world_reset.task is the task the reset node places: the deploy node's
    episode logger derives its lift/fall baselines from that task so they
    cannot drift from the reset targets. *scene* (the world_reset_scene
    launch argument) picks another
    file: a path, or a stem inside sobits_vla_common's config/.
    """
    from ament_index_python.packages import get_package_share_directory
    from sobits_vla_common import layered_config
    config_dir = os.path.join(get_package_share_directory('sobits_vla_common'), 'config')
    if scene:
        ref = os.path.expanduser(scene)
        if not os.path.isfile(ref):
            ref = os.path.join(config_dir, (scene if scene.endswith('.yaml') else scene + '.yaml'))
    else:
        ref = os.path.join(config_dir, 'world_reset_' + robot_name + '.yaml')
    # A layered file (top-level `extends`) is merged first; plain files come back unchanged.
    return layered_config.resolve(ref, 'sobits_vla_common') if os.path.isfile(ref) else ref


def world_reset_scene_of(config_file: str, scene: str = '') -> str:
    """
    World_reset config a deploy run uses: *scene* (the world_reset_scene argument) when given.

    Otherwise the deploy config's own reset.world_reset_scene (a config that needs one scene names
    it, so its launch line cannot forget it), else '' (world_reset_<robot_name>).
    """
    if scene:
        return scene
    try:
        import yaml
        with open(config_file, 'r') as f:
            data = yaml.safe_load(f) or {}
    except (OSError, ValueError):
        return ''
    params = (data.get('/**') or {}).get('ros__parameters') or {}
    return str((params.get('reset') or {}).get('world_reset_scene') or '').strip()


WORLD_RESET_SCENE_DESCRIPTION = (
    'world_reset config YAML (robot reset pose + world_reset.task): a path, '
    'or a stem inside sobits_vla_common config/ (e.g. '
    "world_reset_yubi_floating). Empty = the deploy config's "
    'reset.world_reset_scene, else world_reset_<robot_name>.'
)


def world_reset_actions(
    world_reset_config: str,
    enable_world_reset: bool,
    use_sim_time: bool,
    missing_scene_msg: str,
    robot_name: str,
) -> list:
    """
    Bring up the shared world_reset_node, or log why it was skipped.

    The node is sobits_sim_worlds' world_reset_node.py (~/reset_simulation: ResetSimulation).

    ``missing_scene_msg`` lets each caller keep its own wording for what
    won't happen without the scene (e.g. "STOP/RESET" vs "episode resets").
    Namespaced under ``robot_name`` so its relative service name resolves
    alongside the other VLA-bus nodes in the same namespace.
    """
    if not enable_world_reset:
        return []
    if os.path.isfile(world_reset_config):
        return [Node(
            package='sobits_sim_worlds',
            executable='world_reset_node.py',
            name='world_reset_node',
            namespace=robot_name,
            output='screen',
            # System python, never the pixi env: the gz backend needs the gz-transport
            # bindings it lacks.
            additional_env={'PYTHONNOUSERSITE': '1'},
            parameters=[
                world_reset_config,
                {'use_sim_time': use_sim_time},
            ],
        )]
    return [LogInfo(msg=(
        '[world_reset] no scene YAML at {} -- reset node not started; '
        '{}'.format(world_reset_config, missing_scene_msg)
    ))]


def controller_and_teleop_actions(
    context,
    robot_name: str,
    gamepad_config: str,
    use_sim_time: bool,
) -> list:
    """
    Build the optional real-hardware bring-up actions.

    Controller input-driver include (joy only, no arm/base tracking that'd
    fight the VLA) + gamepad client (play/reset) + a poses-only teleop profile.

    No-op (empty list) when the ``controller`` launch argument is unset --
    the sim default needs neither drivers nor a joy-driven pose button.
    """
    controller = LaunchConfiguration('controller').perform(context).strip()
    if not controller:
        return []

    from ament_index_python.packages import get_package_share_directory
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('sobits_teleop'),
                'launch', 'include', 'controller_input.launch.py')),
            launch_arguments={
                'robot_name': robot_name,
                'device': controller,
                'ros_ip': LaunchConfiguration('ros_ip').perform(context),
                'keyboard_config': os.path.join(
                    get_package_share_directory('sobits_vla_common'),
                    'config', 'keyboard_joy.yaml'),
                'use_sim_time': 'true' if use_sim_time else 'false',
            }.items(),
        ),
        Node(
            package='sobits_vla_common',
            executable='gamepad_clt_node',
            name='gamepad_client',
            namespace=robot_name,
            output='screen',
            parameters=[
                gamepad_config,
                {'use_sim_time': use_sim_time},
            ],
        ),
    ]

    # Poses-only profile (<device>_vla.yaml: no control_velocity/quest_control) so the
    # pose button works without fighting the VLA; reset itself uses world_reset_node instead.
    teleop_share = get_package_share_directory('sobits_teleop')
    teleop_pose_config = os.path.join(
        teleop_share, 'config', robot_name,
        controller + '_vla.yaml')
    if os.path.isfile(teleop_pose_config):
        actions.append(Node(
            package='sobits_teleop',
            executable='sobits_teleop',
            name='sobits_teleop',
            namespace=robot_name,
            output='screen',
            parameters=[
                os.path.join(teleop_share, 'config', robot_name, 'robot.yaml'),
                teleop_pose_config,
                {'use_sim_time': use_sim_time},
            ],
        ))
    else:
        actions.append(LogInfo(msg=(
            '[teleop] no poses-only profile at {} -- reset will not re-pose '
            'the robot.'.format(teleop_pose_config)
        )))

    return actions


def servo_params_file(config_file: str) -> str:
    """
    ``ee_servo.servo_params_file`` of a deploy config as a path ('' when unset).

    A bare name resolves next to the deploy config; the file is applied over
    sobits_teleop's arm_backend_servo.yaml for this run's servo nodes only.
    """
    import yaml

    if not config_file or not os.path.isfile(config_file):
        return ''
    with open(config_file) as f:
        doc = yaml.safe_load(f) or {}
    for block in doc.values():
        params = (block or {}).get('ros__parameters', {}) if isinstance(block, dict) else {}
        name = str((params.get('ee_servo') or {}).get('servo_params_file', '') or '').strip()
        if name:
            path = os.path.join(os.path.dirname(config_file), name)  # absolute name wins
            if not os.path.isfile(path):
                raise FileNotFoundError(f'ee_servo.servo_params_file not found: {path}')
            return path
    return ''


def servo_backend_actions(context, robot_name: str, use_sim_time: bool,
                          config_file: str = '') -> list:
    """
    Bring up sobits_teleop's MoveIt Servo stack for EE action mode.

    No-op unless the ``enable_servo_backend`` launch argument is true. The
    included launch file itself waits up to 60 s for
    /<robot_name>/move_group's parameter services and aborts if they never
    come up -- start move_group first. The deploy config may name extra
    servo params (``ee_servo.servo_params_file``).
    """
    if not str_to_bool(LaunchConfiguration('enable_servo_backend').perform(context)):
        return []

    from ament_index_python.packages import get_package_share_directory
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sobits_teleop'),
            'launch', 'include', 'arm_backend_servo.launch.py')),
        launch_arguments={
            'robot_name': robot_name,
            'use_sim_time': 'true' if use_sim_time else 'false',
            'servo_params_file': servo_params_file(config_file),
        }.items(),
    )]


def node_prefix(context, fake_policy: bool, dream_env: str) -> str:
    """
    Pick the interpreter the deploy node runs on.

    The fake dry run needs no ML stack (system python, no pixi); the Dream-1
    backend runs on the dream library's venv, rclpy reaching it via the ROS
    PYTHONPATH; everything else runs in the pixi env.
    """
    from sobits_vla_common.launch.utils import pixi_prefix, resolve_pixi_env

    if fake_policy:
        return ''
    if dream_env:
        return os.path.join(os.path.expanduser(dream_env), 'bin', 'python')
    manifest = LaunchConfiguration('pixi_manifest').perform(context)
    return pixi_prefix(resolve_pixi_env(context), manifest)


def vlacpp_launch_arguments() -> list:
    """Declare the arguments that switch a deploy config to the vla.cpp backend."""
    return [
        DeclareLaunchArgument(
            'vlacpp_server', default_value='',
            description='vla-server address (tcp://127.0.0.1:5555): runs the checkpoint '
                        'through vla.cpp instead of LeRobot. Empty = the deploy config decides.'),
        DeclareLaunchArgument(
            'vlacpp_probe', default_value='',
            description='Override model.vlacpp.probe_file when non-empty.'),
        DeclareLaunchArgument(
            'vlacpp_gguf', default_value='',
            description='GGUF of `vla_vlacpp export`: also start vla-server with it, at '
                        'vlacpp_server or tcp://127.0.0.1:5555. Empty = the server is started '
                        'by hand.'),
        DeclareLaunchArgument(
            'vlacpp_bin', default_value='~/vla.cpp/vla-server',
            description='vla-server command that vlacpp_gguf starts (scripts/install_vlacpp.sh).'),
    ]


def _vlacpp_gguf_and_server(context) -> tuple:
    gguf = LaunchConfiguration('vlacpp_gguf').perform(context).strip()
    server = LaunchConfiguration('vlacpp_server').perform(context).strip()
    if gguf and not server:
        server = 'tcp://127.0.0.1:5555'
    return gguf, server


def vlacpp_server_actions(context) -> list:
    """Start vla-server for vlacpp_gguf; the launch ends when the server does."""
    gguf, server = _vlacpp_gguf_and_server(context)
    if not gguf:
        return []
    files = [os.path.abspath(os.path.expanduser(p)) for p in (
        LaunchConfiguration('vlacpp_bin').perform(context).strip(), gguf)]
    for path in files:
        if not os.path.isfile(path):
            raise RuntimeError(f'vla.cpp backend: {path} does not exist (see the README).')
    return [ExecuteProcess(
        cmd=[*files, '--bind', server], name='vla_server', output='screen',
        on_exit=[EmitEvent(event=Shutdown(reason='vla-server exited'))])]


def vlacpp_overrides(context) -> dict:
    """Turn the vlacpp_* launch arguments into parameter overrides."""
    _, server = _vlacpp_gguf_and_server(context)
    probe = LaunchConfiguration('vlacpp_probe').perform(context).strip()
    overrides = {}
    if server:
        overrides.update({'model.vlacpp.enabled': True, 'model.vlacpp.server_url': server})
    if probe:
        overrides['model.vlacpp.probe_file'] = os.path.abspath(os.path.expanduser(probe))
    return overrides


def str_to_bool(value: str) -> bool:
    """Parse a launch-argument boolean string."""
    return value.strip().lower() in {'1', 'true', 'yes', 'on'}


def resolve_deploy_config(deploy_config: str, fallback: str = 'deploy_config') -> str:
    """
    Resolve a deploy_config reference to a readable file.

    A stem (with or without .yaml) lives in the package config/, a path is used as given; empty
    falls back to `fallback`. A layered file (top-level `extends`) is merged first.
    """
    from sobits_vla_common import layered_config
    cfg = os.path.expanduser(deploy_config.strip()) if deploy_config else ''
    return layered_config.resolve(cfg or fallback, 'sobits_vla_deploy')
