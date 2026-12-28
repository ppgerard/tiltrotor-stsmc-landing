"""Everything the real T2 needs, in one launch.

    ros2 launch tiltrotor_stsmc_landing t2_hw.launch.py

Brings up, in this order:

  camera_36h11.launch.yml   camera_ros -> image_proc rectify -> apriltag detector
                            (from the apriltag_ros package), publishing
                            /apriltag/detections and the `platform` TF
  extrinsic_check_node      the tag in body axes on /landing/tag_in_body, for the
                            ground check of the camera mounting; commands nothing
  offboard_controller_node  the SMC/STSMC   (skipped when controller_type:=px4)
  the trajectory source     hover_node (hold + steps), landing_trajectory_node
                            (the real landing) or px4_offboard_landing_node (the
                            same landing flown by PX4's own position controller)

GNSS is the position source; the PX4 parameters are listed in
HARDWARE_BRINGUP.md.

It does NOT start the uXRCE-DDS agent -- that belongs to the link, not to this
stack, and it has to be up before anything here is useful:

    MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600     # adjust to your wiring

WHAT TO FLY, IN ORDER. Each step is a superset of the one before, and each one
can fail in a way the next cannot diagnose:

  1. camera_only:=true, everything else off. Verify /landing/tag_in_body has the
     right SIGNS before anything is armed (table in extrinsic_check_node.cpp).
  2. controller_type:=px4, enable_steps:=false. PX4's own position controller
     holds station. If this cannot hold, the estimate is the problem and nothing
     measured after it means anything.
  3. controller_type:=px4, enable_steps:=true.
  4. controller_type:=stsmc, enable_steps:=false, then true.
  5. trajectory:=landing controller_type:=stsmc.

TAKE OFF MANUALLY, ON THE RC, AND HAND OVER AT ALTITUDE. The camera sits ~5 mm
above the tag when the aircraft is on its gear, so nothing decodes on the pad;
the landing guidance acquires the tag in the air. Confirm xy_valid before you
hand over.
"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    stamp = datetime.now().strftime('_%Y%m%d_%H%M%S')   # ros2 bag refuses an existing folder: without it only the first flight is recorded
    share = get_package_share_directory('tiltrotor_stsmc_landing')
    hw_uav = os.path.join(share, 'config', 'exp', 't2_hw_param.yaml')
    hw_topics = os.path.join(share, 'config', 'exp', 'exp_params.yaml')
    gains = os.path.join(share, 'config', 'controller', 'initial_gains_t2.yaml')
    # Hardware-only overlay, loaded AFTER `gains` so it wins. See the file.
    hw_gains = os.path.join(share, 'config', 'exp', 't2_hw_gains.yaml')

    camera_launch = os.path.join(
        get_package_share_directory('apriltag_ros'), 'launch', 'camera_36h11.launch.yml')

    args = [
        DeclareLaunchArgument('controller_type', default_value='px4',
                              description="px4 (PX4's own position controller -- fly this "
                                          "FIRST), or smc / stsmc."),
        DeclareLaunchArgument('enable_steps', default_value='false',
                              description='Run the x/y/z step sequence after the hold. '
                                          'Leave false for a first flight.'),
        DeclareLaunchArgument('altitude', default_value='1.2',
                              description='Hold altitude above the tag [m]'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Start the camera and detector. false if they '
                                          'are already running in another terminal.'),
        DeclareLaunchArgument('camera_only', default_value='false',
                              description='Camera, detector and extrinsic check ONLY -- no '
                                          'controller, no setpoints, nothing that can '
                                          'command the aircraft. This is the extrinsic '
                                          'check of step 1.'),
        DeclareLaunchArgument('trajectory', default_value='hover',
                              description='hover (hold + optional steps), landing (the '
                                          'SMC/STSMC landing) or px4_landing (the same '
                                          'landing guidance flown by PX4 itself) or rc (RC '
                                          'pilot mode: the sticks fly your controller).'),
        DeclareLaunchArgument('estimator', default_value='ekf',
                              description='Landing estimator that STEERS: ekf, '
                                          'complementary or ekf_pose. Both always run.'),
        DeclareLaunchArgument('device', default_value='0',
                              description='camera_ros device index'),
        DeclareLaunchArgument('record', default_value='false',
                              description='ros2 bag record what scoring a landing needs '
                                          '(the same topics as the unified landing).'),
    ]

    ctrl = LaunchConfiguration('controller_type')
    camera_only = LaunchConfiguration('camera_only')

    # camera_only wins over everything: it must not be possible to ask for the
    # extrinsic check and get a node that publishes setpoints as well.
    traj = LaunchConfiguration('trajectory')
    armed = PythonExpression(["'", camera_only, "' != 'true'"])

    def when(expr):
        return IfCondition(PythonExpression(["'", camera_only, "' != 'true' and (", expr, ")"]))

    # The controller is skipped for px4_landing (which sends TrajectorySetpoints
    # straight to PX4) and for controller_type:=px4 -- in both cases PX4 flies, and
    # running ours too would have two sources publishing OffboardControlMode.
    run_smc = when(PythonExpression(
        ["'", traj, "' != 'px4_landing' and '", ctrl, "' != 'px4'"]))
    run_hover = when(PythonExpression(["'", traj, "' == 'hover'"]))
    # RC pilot mode flies YOUR controller; with controller_type:=px4, fly PX4 Position instead.
    run_rc = when(PythonExpression(["'", traj, "' == 'rc' and '", ctrl, "' != 'px4'"]))
    run_landing = when(PythonExpression(["'", traj, "' == 'landing'"]))
    run_px4_landing = when(PythonExpression(["'", traj, "' == 'px4_landing'"]))

    return LaunchDescription(args + [
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(camera_launch),
            launch_arguments={'device': LaunchConfiguration('device')}.items(),
            condition=IfCondition(LaunchConfiguration('camera')),
        ),
        Node(
            package='tiltrotor_stsmc_landing',
            executable='extrinsic_check_node',
            name='extrinsic_check',
            parameters=[hw_uav],
            output='screen',
        ),
        Node(
            package='tiltrotor_stsmc_landing',
            executable='offboard_controller_node',
            name='offboard_controller',
            parameters=[hw_uav, hw_topics, gains, hw_gains, {'controller_type': ctrl}],
            condition=run_smc,
            output='screen',
        ),
        Node(
            package='tiltrotor_stsmc_landing',
            executable='hover_node',
            name='hover',
            parameters=[hw_uav, hw_topics, {
                'hover.altitude': ParameterValue(
                    LaunchConfiguration('altitude'), value_type=float),
                'hover.enable_steps': ParameterValue(
                    LaunchConfiguration('enable_steps'), value_type=bool),
                'hover.use_px4_controller': ParameterValue(
                    PythonExpression(["'", ctrl, "' == 'px4'"]), value_type=bool),
            }],
            condition=run_hover,
            output='screen',
        ),
        Node(
            package='tiltrotor_stsmc_landing',
            executable='rc_pilot_node',
            name='rc_pilot',
            parameters=[hw_uav, hw_topics],
            condition=run_rc,
            output='screen',
        ),
        Node(
            package='tiltrotor_stsmc_landing',
            executable='landing_trajectory_node',
            name='landing_trajectory_publisher',
            parameters=[hw_uav, hw_topics,
                        {'landing_parameters.estimator': LaunchConfiguration('estimator')}],
            condition=run_landing,
            output='screen',
        ),
        Node(
            package='tiltrotor_stsmc_landing',
            executable='px4_offboard_landing_node',
            name='px4_offboard_trajectory_publisher',
            parameters=[hw_uav, hw_topics,
                        {'landing_parameters.estimator': LaunchConfiguration('estimator')}],
            condition=run_px4_landing,
            output='screen',
        ),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--regex',
                 '/landing/.*|/apriltag/detections|/command/trajectory|/fmu/in/(trajectory_setpoint|actuator_.*)|'
                 '/fmu/out/(vehicle_odometry|sensor_combined|vehicle_angular_velocity|actuator_.*|distance_sensor|'
                 'vehicle_local_position.*|vehicle_land_detected|vehicle_status.*)', '-o', ['landing_', traj, '_', ctrl, stamp]],
            condition=when(PythonExpression(["'", LaunchConfiguration('record'), "' == 'true'"])),
            output='screen',
        ),
    ])
