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
Launch the gripper monitor: the spawner of gripper_torque_controller and the node.

Start it after the arm: ros2 launch so_arm101_bringup bringup.launch.py (mock:=true or the real
arm) first, then this file. It does not include bringup.launch.py. The values of the node are in
config/gripper_monitor.yaml (params_file:=... uses another file).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_file = os.path.join(get_package_share_directory('so_arm101_ik'), 'config',
                                'gripper_monitor.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_file,
                              description='parameter file of the node'),
        Node(package='controller_manager', executable='spawner',
             arguments=['gripper_torque_controller', '--controller-manager',
                        '/controller_manager'],
             output='screen'),
        Node(package='so_arm101_ik', executable='gripper_monitor', name='gripper_monitor',
             output='screen', parameters=[LaunchConfiguration('params_file')]),
    ])
