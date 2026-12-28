cmake_minimum_required(VERSION 3.8)
project(tiltrotor_stsmc_landing)

# Optimised unless asked otherwise: without it one control cycle takes about 30 times longer (5 to 14 ms on a laptop) and the 100 Hz loop is lost.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include ${EIGEN3_INCLUDE_DIR})

# ---- Control: offboard_controller_node (SMC / STSMC + allocation) -------------
add_executable(offboard_controller_node
  src/control/smc_controller.cpp
  src/control/st_smc_controller.cpp
  src/control/indi_controller.cpp
  src/control/actuator_allocator.cpp
  src/control/controller_node.cpp
  src/control/controller_node_params.cpp
)
ament_target_dependencies(offboard_controller_node
  rclcpp geometry_msgs trajectory_msgs px4_msgs Eigen3)

# ---- Landing: guidance and estimation shared by both landing nodes -------------
add_library(landing_core STATIC
  src/landing/landing_parameters.cpp
  src/landing/tag_pose_estimator.cpp
  src/landing/relative_state_estimator.cpp
  src/landing/tag_loss_supervisor.cpp
  src/landing/landing_trajectory_base.cpp
  src/landing/landing_phases.cpp
)
ament_target_dependencies(landing_core
  rclcpp geometry_msgs nav_msgs sensor_msgs apriltag_msgs trajectory_msgs px4_msgs
  tf2 tf2_ros tf2_geometry_msgs Eigen3)

# SMC-controlled landing: setpoints on command/trajectory.
add_executable(landing_trajectory_node src/landing/landing_trajectory_node.cpp)
target_link_libraries(landing_trajectory_node landing_core)
ament_target_dependencies(landing_trajectory_node rclcpp)

# PX4-controlled landing (the baseline): setpoints straight to PX4.
add_executable(px4_offboard_landing_node src/landing/px4_offboard_landing_node.cpp)
target_link_libraries(px4_offboard_landing_node landing_core)
ament_target_dependencies(px4_offboard_landing_node rclcpp px4_msgs)

# ---- Perception: ground check of the camera extrinsic (commands nothing) -------
add_executable(extrinsic_check_node src/perception/extrinsic_check_node.cpp)
ament_target_dependencies(extrinsic_check_node rclcpp geometry_msgs tf2_ros Eigen3)

# ---- Simple trajectory publishers ----------------------------------------------

# Fixed setpoint for gain tuning and chattering measurements (trajectory:=tuning).
add_executable(steps_publisher_node src/trajectories/tuning_node.cpp)
ament_target_dependencies(steps_publisher_node rclcpp trajectory_msgs tf2)

# Bounded hover and step profile for bring-up (SITL and hardware).
add_executable(hover_node src/trajectories/hover_node.cpp)
ament_target_dependencies(hover_node rclcpp geometry_msgs trajectory_msgs px4_msgs Eigen3)

# RC pilot mode: the sticks fly your controllers in offboard (trajectory:=rc).
add_executable(rc_pilot_node src/trajectories/rc_pilot_node.cpp)
ament_target_dependencies(rc_pilot_node rclcpp trajectory_msgs px4_msgs Eigen3)

install(TARGETS
  offboard_controller_node
  landing_trajectory_node
  px4_offboard_landing_node
  extrinsic_check_node
  steps_publisher_node
  hover_node
  rc_pilot_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/identification.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # ROS-free offline checks (~1 s each, no simulator). Each is a standalone
  # executable returning non-zero on failure; run them with `colcon test` or
  # directly from the build directory.
  foreach(_t
      sta_reaching_law_test
      reference_rate_filter_test
      odometry_watchdog_test
      external_force_observer_test
      reference_model_test
      relative_state_filter_test
      contact_detector_test
      heading_planner_test)
    add_executable(${_t} test/${_t}.cpp)
    target_link_libraries(${_t} Eigen3::Eigen)
    add_test(NAME ${_t} COMMAND ${_t})
  endforeach()

  # The INDI law is a translation unit; its test links it, and the STSMC law it
  # is checked against in the kSta case. Both are ROS-free.
  add_executable(indi_controller_test test/indi_controller_test.cpp
                 src/control/indi_controller.cpp src/control/st_smc_controller.cpp)
  target_link_libraries(indi_controller_test Eigen3::Eigen)
  add_test(NAME indi_controller_test COMMAND indi_controller_test)

  # RC pilot mapping: ROS-free logic; px4_msgs only for the frame header's includes.
  add_executable(rc_pilot_test test/rc_pilot_test.cpp)
  target_link_libraries(rc_pilot_test Eigen3::Eigen)
  ament_target_dependencies(rc_pilot_test px4_msgs)
  add_test(NAME rc_pilot_test COMMAND rc_pilot_test)
endif()

ament_package()
