# px4-offboard-smc

Sliding-mode control of a T2 Cruza tiltrotor VTOL in PX4 offboard
direct-actuator mode, and AprilTag precision landing on a static platform.
Master's thesis work. ROS 2 package `px4_offboard_lowlevel`.

## How the pieces fit

```
                 /apriltag/detections, platform TF, camera_info
                                   |
 PX4 odometry, rangefinder ------> landing node --------------------> command/trajectory
                                  (guidance + estimation)                   |
                                                                             v
 PX4 odometry, vehicle_status -----------------------------------> offboard_controller_node
                                                                  (SMC / STSMC + allocation)
                                                                             |
                                                  /fmu/in/actuator_motors, actuator_servos
```

The landing node decides WHERE the vehicle should be (a 100 Hz reference);
the controller node decides HOW to get there (rotor speeds and tilt angles).
`px4_offboard_landing_node` runs the identical guidance but hands the reference
to PX4's own position controller instead: the baseline for comparisons.

## Layout

```
include/px4_offboard_lowlevel/     src/
  common/                            control/
    control_config.h                   controller_node.cpp         ROS I/O, control cycle
    px4_frame_conversions.h            controller_node_params.cpp  parameter loading
    camera_extrinsics.h                smc_controller.cpp
  control/                             st_smc_controller.cpp
    controller_base.h                  actuator_allocator.cpp
    smc_controller.h                 landing/
    st_smc_controller.h                landing_trajectory_base.cpp ROS I/O, control cycle
    sta_reaching_law.h                 landing_phases.cpp          the four phases
    actuator_allocator.h               landing_parameters.cpp
    qp_allocator.h                     tag_pose_estimator.cpp
    controller_node.h                  relative_state_estimator.cpp
  landing/                             tag_loss_supervisor.cpp
    landing_trajectory_base.h          landing_trajectory_node.cpp     executable
    landing_parameters.h               px4_offboard_landing_node.cpp   executable
    attitude_history.h               perception/
    tag_pose_estimator.h               tag_ev_bridge_node.cpp      tag -> EKF2 external vision
    relative_state_estimator.h       trajectories/
    relative_state_filter.h            tuning_node.cpp             fixed setpoint (steps_publisher_node)
    range_geometry.h                   circle_trajectory_node.cpp
    tag_loss_ladder.h                  indoor_hover_node.cpp       bring-up hover and steps
    tag_loss_supervisor.h
    contact_detector.h
    reference_model.h
    diagnostics_publisher.h
test/                               offline, ROS-free checks (no simulator)
config/  launch/  scripts/  resource/
```

### Control (`control/`)

- **`ControllerBase`** holds what both laws share: vehicle parameters, state and
  reference, the momentum-based external-force observer, and the attitude
  pipeline (desired force -> desired attitude -> filtered reference rate ->
  Lee (2010) attitude errors -> gyroscopic feedforward).
- **`SmcController`** (`controller_type:=smc`): boundary-layer SMC, the
  comparison baseline.
- **`StSmcController`** (`controller_type:=stsmc`): super-twisting SMC. The
  translational loop optionally uses a fast-terminal surface and the uniform-STA
  and K4 terms (`sta_reaching_law.h`); the attitude loop is super-twisting or a
  geometric PID (`control_gains.geometric_rot`).
- **`ActuatorAllocator`**: wrench -> rotor speeds and tilts -> normalised PX4
  commands. Tricopter 3x3 pseudo-inverse with yaw from differential tilt, the
  constrained QP (`qp_allocator.h`), or a quadrotor X.

### Landing (`landing/`)

`LandingTrajectoryNodeBase` runs the four-phase state machine:

| Phase | What it does | Leaves when |
|---|---|---|
| 1 approach | fly to 3 m above the tag (or search at the odometry hold point) | settled over a fresh tag, airborne, in offboard |
| 2 descent | descend on the tag inside a cone that narrows with height | below `commit_altitude`, aligned, tag fresh |
| 3 commit | fixed-rate descent, XY frozen or steered while the tag is fresh | contact detected, or timeout |
| 4 touchdown | disarm (forced if PX4 disagrees) | disarmed |

It is built from components, each in its own file:

| Component | Role |
|---|---|
| `LandingParameters` | every `landing_parameters.*` key, declared in one place |
| `RelativeStateEstimator` | the default steering estimate: EKF on the tag's corner pixels, the raw rangefinder and the odometry (`relative_state_filter.h`) |
| `TagPoseEstimator` | complementary filter on the detector's TF pose; always runs, steers with `estimator:=complementary` |
| `AttitudeHistory` | attitude at a measurement's own timestamp |
| `TagLossSupervisor` | Coast / Hold / Reacquire / Abort failsafe (`tag_loss_ladder.h` decides the tier) |
| `ContactDetector` | touchdown evidence (PX4's land detector is meaningless in direct-actuator mode) |
| `ReferenceModel` | third-order, jerk-limited reference generator |
| `DiagnosticsPublisher` | `/landing/*` telemetry |

## Executables and launch files

| Executable | Launched by |
|---|---|
| `offboard_controller_node` | `t2_sitl`, `t2_hw`, `t2_indoor_hover`, `x500_sitl` |
| `landing_trajectory_node` | `trajectory:=landing` |
| `px4_offboard_landing_node` | `trajectory:=px4_landing` (no controller node) |
| `steps_publisher_node` | `trajectory:=tuning` (fixed setpoint, gain tuning) |
| `circle_trajectory_node` | `trajectory:=circle` |
| `indoor_hover_node` | `t2_hw`, `t2_indoor_hover` |
| `tag_ev_bridge_node` | `t2_hw`, `t2_indoor_hover` (the tag as EKF2's aiding source) |

```
ros2 launch px4_offboard_lowlevel t2_sitl.launch.py trajectory:=landing controller_type:=stsmc
```

`t2_sitl.launch.py` starts only the ROS nodes: PX4, Gazebo and the XRCE agent
come from `tools/sim_up.sh` (outside this package). Hardware bring-up is in
`HARDWARE_BRINGUP.md`.

## Configuration

| File | Used by | Contents |
|---|---|---|
| `config/controller/initial_gains_t2.yaml` | SITL and hardware | control-law gains; lists the thesis configuration |
| `config/uav_parameters/t2_param.yaml` | SITL | vehicle model, allocation, landing guidance |
| `config/sitl/sitl_params.yaml` | SITL | PX4 topic names |
| `config/exp/t2_hw_param.yaml` | hardware | vehicle model, allocation, landing (camera, filter R) |
| `config/exp/exp_params.yaml` | hardware | PX4 topic names |
| `config/exp/t2_hw_gains.yaml` | hardware | gain overrides loaded after the shared gains |
| `config/*/x500*` | x500 SITL | quadrotor |

The hardware launch does NOT load `t2_param.yaml`: every landing parameter
missing from `t2_hw_param.yaml` takes its C++ default (`landing_parameters.h`).
The guidance values that differ from those defaults are therefore repeated in
`t2_hw_param.yaml`, so both rigs fly the same guidance; keep the two in step.

## Build and test

```
colcon build --packages-select px4_offboard_lowlevel
colcon test --packages-select px4_offboard_lowlevel && colcon test-result --verbose
```

Never build with `--symlink-install`: the campaign tools swap the INSTALLED
yaml files, and with symlinks they would write into the tracked sources.

The seven suites in `test/` are ROS-free and run in about a second without a
simulator: reaching law and terminal surface, reference-rate filter,
external-force observer, lean/tilt split, QP allocator, reference model, and the
relative-state filter with the rangefinder geometry and the tag-loss ladder.
