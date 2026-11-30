# Copyright 2026 hiro
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Gripper monitor node: commands in, values out (docs/manual/gripper_monitor.md).

In : /gripper/command (Float64, 0 = open .. 1 = closed) -> the action of gripper_controller,
     /gripper/torque_limit (Float64, 0..1) -> gripper_torque_controller/commands.
Out: /gripper/load (signed, 0.1 %), load_raw, current_raw, voltage, temperature, position
     (Float64, from /dynamic_joint_states and /joint_states), /gripper/state (String), and the
     text overlay of RViz only when rviz_2d_overlay_msgs can be imported.
load_raw and current_raw are the register values as they are (not converted).
/gripper/load is signed_load() of load_raw: + closing, - opening, 1000 = 100 % (interpretation).
The thresholds of the state are provisional (config/gripper_monitor.yaml).
"""

import math
import sys

from control_msgs.action import GripperCommand
from control_msgs.msg import DynamicJointState
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String

from . import gripper_calc as gc

try:
    from rviz_2d_overlay_msgs.msg import OverlayText
except ImportError:
    OverlayText = None

JOINT = 'gripper'
GRIPPER_ACTION = '/gripper_controller/gripper_cmd'
TORQUE_COMMANDS = '/gripper_torque_controller/commands'
VALUES = ('load_raw', 'current_raw', 'voltage', 'temperature')
OUT_NAMES = VALUES + ('load', 'position')
PUBLISH_RATE_HZ = 20.0


class GripperMonitorNode(Node):

    def __init__(self):
        super().__init__('gripper_monitor')
        defaults = {
            'open_rad': 1.0,            # SRDF group_state open (gripper)
            'closed_rad': 0.0,          # SRDF group_state close (gripper)
            # Provisional values: to be decided on the real arm.
            'load_threshold': 100.0,    # signed load (0.1 %, closing +) for holding
            'stop_speed': 0.05,         # rad/s: slower than this is stopped
            'speed_window_s': 0.2,      # s
            'hold_margin': 0.05,        # rad: holding needs this much above closed_rad
            'empty_margin': 0.03,       # rad: at or below this above closed_rad is empty
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: float(self.get_parameter(name).value) for name in defaults}
        if self.p['hold_margin'] < self.p['empty_margin'] or self.p['speed_window_s'] <= 0.0:
            raise ValueError('hold_margin must be >= empty_margin and speed_window_s > 0')
        if self.p['open_rad'] == self.p['closed_rad']:
            raise ValueError('open_rad and closed_rad must differ')
        self.values = {name: math.nan for name in VALUES}
        self.load = math.nan
        self.position = math.nan
        self.torque_limit = math.nan
        self.speed = gc.SpeedEstimator(self.p['speed_window_s'])

        self.client = ActionClient(self, GripperCommand, GRIPPER_ACTION)
        self.torque_pub = self.create_publisher(Float64MultiArray, TORQUE_COMMANDS, 10)
        self.value_pubs = {name: self.create_publisher(Float64, '/gripper/' + name, 10)
                           for name in OUT_NAMES}
        self.state_pub = self.create_publisher(String, '/gripper/state', 10)
        self.overlay_pub = None
        if OverlayText is None:
            self.get_logger().info('rviz_2d_overlay_msgs cannot be imported: no overlay '
                                   '(everything else works)')
        else:
            self.overlay_pub = self.create_publisher(OverlayText, '/gripper/overlay', 10)
        self.create_subscription(Float64, '/gripper/command', self._on_command, 10)
        self.create_subscription(Float64, '/gripper/torque_limit', self._on_torque_limit, 10)
        self.create_subscription(DynamicJointState, '/dynamic_joint_states',
                                 self._on_dynamic, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._on_timer)

    def _on_command(self, msg):
        if not math.isfinite(msg.data):
            self.get_logger().warn('/gripper/command is not finite: ignored')
            return
        rad = gc.amount_to_rad(msg.data, self.p['open_rad'], self.p['closed_rad'])
        if not self.client.server_is_ready():
            self.get_logger().error('the gripper action %s is not available: not sent' %
                                    GRIPPER_ACTION)
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(rad)
        goal.command.max_effort = 0.0
        self.get_logger().info('gripper %.3f -> position %.3f rad' % (msg.data, rad))
        self.client.send_goal_async(goal)  # a newer goal replaces the older one

    def _on_torque_limit(self, msg):
        if not math.isfinite(msg.data):
            self.get_logger().warn('/gripper/torque_limit is not finite: ignored')
            return
        value = gc.clamp_unit(msg.data)
        if value != msg.data:
            self.get_logger().warn('/gripper/torque_limit %.3f is outside 0..1: sent as %.1f' %
                                   (msg.data, value))
        self.torque_limit = value
        self.torque_pub.publish(Float64MultiArray(data=[float(value)]))

    def _on_dynamic(self, msg):
        if JOINT not in msg.joint_names:
            return
        found = msg.interface_values[msg.joint_names.index(JOINT)]
        table = dict(zip(found.interface_names, found.values))
        for name in VALUES:
            self.values[name] = float(table.get(name, math.nan))
            self.value_pubs[name].publish(Float64(data=self.values[name]))
        self.load = gc.signed_load(self.values['load_raw'])
        self.value_pubs['load'].publish(Float64(data=self.load))

    def _on_joint_states(self, msg):
        if JOINT not in msg.name or not msg.position:
            return
        self.position = float(msg.position[msg.name.index(JOINT)])
        self.speed.add(self.get_clock().now().nanoseconds * 1e-9, self.position)
        self.value_pubs['position'].publish(Float64(data=self.position))

    def _on_timer(self):
        params = dict(self.p)
        state = gc.classify(self.load, self.position, self.speed.speed(), params)
        self.state_pub.publish(String(data=state))
        if self.overlay_pub is not None:
            self.overlay_pub.publish(self._overlay(state))

    def _overlay(self, state):
        msg = OverlayText()
        msg.action = OverlayText.ADD
        msg.width, msg.height = 260, 110
        msg.horizontal_distance, msg.vertical_distance = 10, 10
        msg.text_size = 14.0
        msg.line_width = 2
        msg.horizontal_alignment = OverlayText.LEFT
        msg.vertical_alignment = OverlayText.TOP
        msg.font = 'DejaVu Sans Mono'
        msg.fg_color.r, msg.fg_color.g, msg.fg_color.b, msg.fg_color.a = 0.1, 1.0, 0.9, 1.0
        msg.bg_color.a = 0.4
        msg.text = ('gripper: %s\nload: %.1f %%\ntorque_limit: %.2f\ntemperature: %.0f C' %
                    (state, self.load / 10.0, self.torque_limit,
                     self.values['temperature']))
        return msg


def main(args=None):
    """Run the node until Ctrl-C (SIGINT)."""
    rclpy.init(args=args)
    exit_code = 0
    node = None
    try:
        node = GripperMonitorNode()
        rclpy.spin(node)
    except ValueError as error:
        print('gripper_monitor stopped: %s' % error, file=sys.stderr)
        exit_code = 2
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code:
        sys.exit(exit_code)


if __name__ == '__main__':
    main()
