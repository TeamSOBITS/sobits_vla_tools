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
Inference visualizer: Rerun web viewer of predicted chunks vs the robot's motion.

  ros2 launch sobits_vla_visualization inference_viz.launch.py robot_name:=yubi_floating \
      save_dir:=~/colcon_ws/src/_recordings/viz \
      extra_cameras:="['/yubi_floating/head_camera/color/image_raw/compressed']"
Open http://<bind_ip>:<web_port> (default http://127.0.0.1:9090).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sobits_vla_common.launch.utils import (
    default_pixi_manifest, pixi_launch_arguments, pixi_prefix, resolve_pixi_env)
import yaml

_DEFAULT_PIXI_MANIFEST = default_pixi_manifest()
_ARGS = {
    'robot_name': ('yubi_floating', 'Robot namespace (robot_description, joint_states, deploy).'),
    'deploy_node': ('sobits_vla_deploy', 'Deploy node name: <robot>/<deploy_node>/action_chunk.'),
    'fixed_frame': ('base_footprint', '3D view frame; trails are expressed in it.'),
    'extra_cameras': ('[]', 'Extra image topics to show (YAML list), e.g. a third-person camera.'),
    'ghost': ('end', 'Ghost robot at the last chunk row (end), the row due now (due), or off.'),
    'view_distance': ('0.7', 'Start distance [m] of the 3D eye from the TCPs.'),
    'robot_description_topic': ('/{robot}/robot_description',
                                'URDF topic ({robot} = robot_name).'),
    'joint_states_topic': ('', 'Measured joints; "" = the one the deploy feed names.'),
    'save_dir': ('', 'Write one <episode>.rrd per episode here; "" = live only.'),
    'bind_ip': ('127.0.0.1', '0.0.0.0 to open the viewer from other machines.'),
    'web_port': ('9090', 'Web viewer port.'),
    'grpc_port': ('9876', 'Rerun relay port.'),
    'use_sim_time': ('true', 'Stamp with /clock.'),
}


def _node(context, *args, **kwargs):
    v = {k: LaunchConfiguration(k).perform(context) for k in _ARGS}
    prefix = pixi_prefix(resolve_pixi_env(context),
                         LaunchConfiguration('pixi_manifest').perform(context))
    params = {
        'robot': v['robot_name'], 'deploy_node': v['deploy_node'],
        'fixed_frame': v['fixed_frame'],
        'extra_cameras': list(yaml.safe_load(v['extra_cameras']) or ['']),
        'ghost': v['ghost'], 'view_distance': float(v['view_distance']),
        'robot_description_topic': v['robot_description_topic'],
        'joint_states_topic': v['joint_states_topic'], 'save_dir': v['save_dir'],
        'bind_ip': v['bind_ip'], 'web_port': int(v['web_port']), 'grpc_port': int(v['grpc_port']),
        'use_sim_time': v['use_sim_time'].lower() in ('1', 'true', 'yes'),
    }
    return [Node(package='sobits_vla_visualization', executable='inference_viz',
                 name='sobits_vla_inference_viz', output='screen', prefix=prefix or None,
                 parameters=[params])]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in _ARGS.items()]
        + pixi_launch_arguments(_DEFAULT_PIXI_MANIFEST)
        + [OpaqueFunction(function=_node)])
