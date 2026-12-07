"""T2 in SITL: the controller and a trajectory source. PX4, Gazebo and the
uXRCE-DDS agent must already be running.

    ros2 launch tiltrotor_stsmc_landing t2_sitl.launch.py trajectory:=landing \
        controller_type:=stsmc thesis_config:=stsmc_geometric

thesis_config loads one of the overlays in config/thesis/ after the default
files, which reproduces the configuration of that arm of the thesis campaigns.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'tiltrotor_stsmc_landing'


def _nodes(context):
    share = get_package_share_directory(PACKAGE)
    uav = os.path.join(share, 'config', 'uav_parameters', 't2_param.yaml')
    sitl = os.path.join(share, 'config', 'sitl', 'sitl_params.yaml')
    gains = os.path.join(share, 'config', 'controller', 'initial_gains_t2.yaml')

    trajectory = context.perform_substitution(LaunchConfiguration('trajectory'))
    controller_type = context.perform_substitution(LaunchConfiguration('controller_type'))
    estimator = context.perform_substitution(LaunchConfiguration('estimator'))
    thesis_config = context.perform_substitution(LaunchConfiguration('thesis_config'))

    overlay = []
    if thesis_config != 'none':
        path = os.path.join(share, 'config', 'thesis', thesis_config + '.yaml')
        if not os.path.isfile(path):
            raise RuntimeError(f"thesis_config '{thesis_config}': no file {path}")
        overlay = [path]

    nodes = []
    # The controller is not launched for px4_landing, which sends setpoints
    # straight to PX4 (running both would fight for control).
    if trajectory != 'px4_landing':
        nodes.append(Node(
            package=PACKAGE, executable='offboard_controller_node', name='offboard_controller',
            parameters=[uav, sitl, gains] + overlay + [{'controller_type': controller_type}]))
    landing = [uav] + overlay + [{'landing_parameters.estimator': estimator}]
    if trajectory == 'landing':
        nodes.append(Node(package=PACKAGE, executable='landing_trajectory_node',
                          name='landing_trajectory_publisher', parameters=landing))
    elif trajectory == 'px4_landing':
        nodes.append(Node(package=PACKAGE, executable='px4_offboard_landing_node',
                          name='px4_offboard_trajectory_publisher', parameters=landing))
    elif trajectory == 'tuning':
        nodes.append(Node(package=PACKAGE, executable='steps_publisher_node',
                          name='steps_publisher'))
    elif trajectory == 'rc':
        # RC pilot mode: the sticks fly the controller (docs/knowledge/rc-pilot-mode.md).
        nodes.append(Node(package=PACKAGE, executable='rc_pilot_node', name='rc_pilot',
                          parameters=[sitl]))
    elif trajectory != 'none':
        raise RuntimeError(f"trajectory '{trajectory}': expected none, landing, px4_landing, tuning or rc")
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'trajectory', default_value='none',
            description='Trajectory source: none, landing, px4_landing, tuning '
                        '(a fixed setpoint, for gain tuning) or rc (RC pilot mode).'),
        DeclareLaunchArgument(
            'controller_type', default_value='smc',
            description='Control law of offboard_controller_node: smc, stsmc or indi.'),
        DeclareLaunchArgument(
            'estimator', default_value='ekf',
            description='Estimator the landing guidance steers on: ekf (relative-state EKF on '
                        'the tag corner pixels), complementary (fixed-gain filter on the tag '
                        'pose) or ekf_pose (the EKF fed the tag pose). All run either way.'),
        DeclareLaunchArgument(
            'thesis_config', default_value='none',
            description='none, stsmc_geometric or stsmc_rotational: an overlay from '
                        'config/thesis/ loaded after the defaults.'),
        OpaqueFunction(function=_nodes),
    ])
