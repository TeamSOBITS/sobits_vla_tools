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

"""URDF FK: chains, revolute/prismatic/floating/mimic joints, relative poses."""

import math

import numpy as np
from sobits_vla_visualization.kinematics import Kinematics

URDF = """<robot name="r">
  <link name="base"/><link name="lift"/><link name="arm"/><link name="tcp"/>
  <link name="finger"/><link name="finger2"/><link name="hand"/><link name="hand_tcp"/>
  <joint name="lift_joint" type="prismatic"><parent link="base"/><child link="lift"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 0 1"/></joint>
  <joint name="shoulder" type="revolute"><parent link="lift"/><child link="arm"/>
    <origin xyz="0.1 0 0"/><axis xyz="0 0 1"/></joint>
  <joint name="tcp_joint" type="fixed"><parent link="arm"/><child link="tcp"/>
    <origin xyz="0.3 0 0"/></joint>
  <joint name="f1" type="revolute"><parent link="tcp"/><child link="finger"/>
    <axis xyz="0 1 0"/></joint>
  <joint name="f2" type="revolute"><parent link="tcp"/><child link="finger2"/>
    <axis xyz="0 1 0"/><mimic joint="f1" multiplier="-2" offset="0.1"/></joint>
  <joint name="mount" type="floating"><parent link="base"/><child link="hand"/></joint>
  <joint name="hand_tcp_joint" type="fixed"><parent link="hand"/><child link="hand_tcp"/>
    <origin xyz="0 0 0.05"/></joint>
</robot>"""


def test_root_and_chain():
    k = Kinematics(URDF)
    assert k.root == 'base'
    assert [j.name for j in k.chain('tcp')] == ['lift_joint', 'shoulder', 'tcp_joint']
    assert k.has('tcp') and k.has('base') and not k.has('nope')


def test_revolute_and_prismatic_fk():
    k = Kinematics(URDF)
    m = k.pose('tcp', {'lift_joint': 0.2, 'shoulder': math.pi / 2})
    assert np.allclose(m[:3, 3], [0.1, 0.3, 0.7])


def test_relative_pose_drops_the_common_part():
    k = Kinematics(URDF)
    m = k.relative('lift', 'tcp', {'lift_joint': 0.3, 'shoulder': 0.0})
    assert np.allclose(m[:3, 3], [0.4, 0.0, 0.0])


def test_mimic_follows_its_source():
    k = Kinematics(URDF)
    assert k.value(k.joints['f2'], {'f1': 0.5}) == -0.9


def test_floating_joint_takes_a_pose():
    k = Kinematics(URDF)
    pose = np.eye(4)
    pose[:3, 3] = [1.0, 2.0, 3.0]
    m = k.pose('hand_tcp', {}, {'mount': pose})
    assert np.allclose(m[:3, 3], [1.0, 2.0, 3.05])
