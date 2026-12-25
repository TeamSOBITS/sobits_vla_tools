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
SAFE failure monitor node (wiring only; logic in safe/monitor.py).

Subscribes the deploy node's policy_features and status, runs the exported
SAFE-MLP probe (safe/train.py --export) and publishes, at monitor.publish_hz,
~/score and ~/threshold (Float32), ~/failure (Bool) and ~/prediction (String
"success" | "failure"; "idle" while not playing). monitor.sensitivity can
be changed at runtime; the band is recomputed without retraining.
"""

from rcl_interfaces.msg import (
    FloatingPointRange, ParameterDescriptor, SetParametersResult,
)
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sobits_interfaces.msg import VlaStatus
from sobits_vla_common.param_schema import declare_from_schema, P, read_schema
from sobits_vla_deploy.safe.monitor import SafeEpisode, SafeMonitor
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

_SCHEMA = {
    'monitor': {
        'file': P(''),
        'publish_hz': P(10.0),
        'sensitivity': P(0.2, descriptor=ParameterDescriptor(
            description='Fraction of successful runs that may false-alarm '
                        '(conformal alpha): 0 = almost never, 1 = always',
            floating_point_range=[FloatingPointRange(
                from_value=0.0, to_value=1.0, step=0.0)])),
    },
    'deploy': {
        'features_topic': P('sobits_vla_deploy/policy_features'),
        'status_topic': P('sobits_vla_deploy/status'),
    },
}


class SafeMonitorNode(Node):
    """ROS wiring around SafeEpisode."""

    def __init__(self) -> None:
        super().__init__('vla_safe_monitor')
        declare_from_schema(self, _SCHEMA)
        params = read_schema(self, _SCHEMA)
        path = str(params.monitor.file)
        if not path:
            raise RuntimeError('monitor.file is required (safe/train.py --export output)')
        self._episode = SafeEpisode(SafeMonitor(path))
        self._clamp_logged = False
        self._apply_sensitivity(float(params.monitor.sensitivity))
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._pub_score = self.create_publisher(Float32, '~/score', 10)
        self._pub_thr = self.create_publisher(Float32, '~/threshold', 10)
        self._pub_fail = self.create_publisher(Bool, '~/failure', 10)
        self._pub_pred = self.create_publisher(String, '~/prediction', 10)
        self.create_subscription(
            Float32MultiArray, str(params.deploy.features_topic), self._on_feat, 10)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            VlaStatus, str(params.deploy.status_topic), self._on_status, status_qos)
        self.create_timer(1.0 / float(params.monitor.publish_hz), self._publish)
        self.get_logger().info('SAFE monitor loaded {} (sensitivity {})'.format(
            path, self._episode.monitor.sensitivity))

    def _apply_sensitivity(self, value: float) -> None:
        mon = self._episode.monitor
        if mon.cal is None:
            self.get_logger().warn('old monitor file: fixed band at sensitivity '
                                   '{}; re-export to tune it'.format(mon.sensitivity))
            return
        if not mon.set_sensitivity(value) and not self._clamp_logged:
            self._clamp_logged = True
            self.get_logger().warn(
                'sensitivity {} is below 1/(n+1) for {} calibration runs; '
                'using the max calibration residual'.format(value, len(mon.cal[2])))

    def _on_set_parameters(self, params) -> SetParametersResult:
        for p in params:
            if p.name != 'monitor.sensitivity':
                continue
            try:
                if self._episode.monitor.cal is None:
                    raise ValueError('old monitor file has a fixed band; re-export it')
                self._apply_sensitivity(float(p.value))
            except (TypeError, ValueError) as e:
                return SetParametersResult(successful=False, reason=str(e))
        return SetParametersResult(successful=True)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_status(self, msg: VlaStatus) -> None:
        self._episode.on_status(msg.event == VlaStatus.EVENT_STARTED,
                                msg.state == VlaStatus.STATE_PLAYING, self._now())

    def _on_feat(self, msg: Float32MultiArray) -> None:
        self._episode.on_feature(msg.data, self._now())

    def _publish(self) -> None:
        p = self._episode.predict(self._now())
        self._pub_score.publish(Float32(data=p.score))
        self._pub_thr.publish(Float32(data=p.threshold))
        self._pub_fail.publish(Bool(data=p.failure))
        self._pub_pred.publish(String(data=p.prediction))


def main(args=None):
    """Spin the monitor node."""
    rclpy.init(args=args)
    node = SafeMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
