# tiltrotor-stsmc-landing

Super-twisting sliding-mode control of a HeeWing T2 Cruza tiltrotor in PX4
offboard direct-actuator mode, and AprilTag precision landing on a static
platform. Code of the master's thesis *Commande par mode glissant super-twisting
pour l'atterrissage autonome de précision par vision d'un SATP à voilure fixe et
rotors basculants* (Paul Gérard, ÉTS). ROS 2 package `tiltrotor_stsmc_landing`.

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
include/tiltrotor_stsmc_landing/   src/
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
    controller_node.h                  tag_pose_estimator.cpp
  landing/                             relative_state_estimator.cpp
    landing_trajectory_base.h          tag_loss_supervisor.cpp
    landing_parameters.h               landing_trajectory_node.cpp     executable
    attitude_history.h                 px4_offboard_landing_node.cpp   executable
    tag_pose_estimator.h             perception/
    relative_state_estimator.h         extrinsic_check_node.cpp    camera mounting check
    relative_state_filter.h          trajectories/
    range_geometry.h                   tuning_node.cpp             fixed setpoint (steps_publisher_node)
    tag_loss_ladder.h                  hover_node.cpp              bring-up hover and steps
    tag_loss_supervisor.h
    contact_detector.h
    reference_model.h
    diagnostics_publisher.h
test/                               offline, ROS-free checks (no simulator)
config/  launch/  scripts/
```

### Control (`control/`)

- **`ControllerBase`** holds what both laws share: vehicle parameters, state and
  reference, the momentum-based external-force observer, and the attitude
  pipeline (desired force -> desired attitude -> filtered reference rate ->
  Lee (2010) attitude errors -> gyroscopic feedforward).
- **`SmcController`** (`controller_type:=smc`): boundary-layer SMC, the
  comparison baseline.
- **`IndiController`** (`controller_type:=indi`, this branch only):
  incremental nonlinear dynamic inversion in the attitude loop, with a PD or
  super-twisting translational loop (`INDI_trans_law`); see the header for its
  options. Added after the thesis; used as a baseline in later work.
- **`StSmcController`** (`controller_type:=stsmc`): super-twisting SMC. The
  translational loop optionally uses a fast-terminal surface and the uniform-STA
  and K4 terms (`sta_reaching_law.h`); the attitude loop is super-twisting or a
  geometric PID (`control_gains.geometric_rot`).
- **`ActuatorAllocator`**: wrench -> rotor speeds and tilts -> normalised PX4
  commands. Tricopter 3x3 pseudo-inverse with yaw from differential tilt, or a
  quadrotor X (x500).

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
| `offboard_controller_node` | `t2_sitl`, `t2_hw`, `x500_sitl` |
| `landing_trajectory_node` | `trajectory:=landing` |
| `px4_offboard_landing_node` | `trajectory:=px4_landing` (no controller node) |
| `steps_publisher_node` | `trajectory:=tuning` (fixed setpoint, gain tuning) |
| `hover_node` | `t2_hw` (`trajectory:=hover`, hold and steps for bring-up) |
| `extrinsic_check_node` | `t2_hw` (tag in body axes, for the camera mounting check) |

```
ros2 launch tiltrotor_stsmc_landing t2_sitl.launch.py trajectory:=landing controller_type:=stsmc
```

`t2_sitl.launch.py` starts only the ROS nodes: PX4, Gazebo and the uXRCE-DDS
agent must already be running (see Simulation below). Hardware bring-up is in
`HARDWARE_BRINGUP.md`.

## Thesis configurations

The thesis compares two STSMC variants against PX4's own position controller,
all flying the same landing guidance. Their configurations are overlays in
`config/thesis/`, loaded after the default files:

```
ros2 launch tiltrotor_stsmc_landing t2_sitl.launch.py trajectory:=landing \
    controller_type:=stsmc thesis_config:=stsmc_geometric     # or stsmc_rotational
ros2 launch tiltrotor_stsmc_landing t2_sitl.launch.py trajectory:=px4_landing
```

The tag `thesis-campaign` marks the commit that flew the thesis Monte-Carlo
campaigns. The code was reorganised afterwards (checked to give the same
commands on a replay and the same landings in SITL), and the options the thesis
configurations leave off were then removed.

## Configuration

| File | Used by | Contents |
|---|---|---|
| `config/controller/initial_gains_t2.yaml` | SITL and hardware | control-law gains |
| `config/thesis/*.yaml` | SITL | the thesis variants, as overlays |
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

## Simulation

The SITL setup uses forks of PX4 and of its Gazebo models:

| Repository | Branch | Contents |
|---|---|---|
| [ppgerard/PX4-Autopilot](https://github.com/ppgerard/PX4-Autopilot) | `vtol` | the T2 airframe (`4047_gz_t2_cruza_vtol`) and the bridged topics |
| [ppgerard/PX4-gazebo-models](https://github.com/ppgerard/PX4-gazebo-models) | `main` | the T2 model, the AprilTag pad and the wind worlds |
| [ppgerard/gz-body-aero](https://github.com/ppgerard/gz-body-aero) | `main` | the aerodynamic plugin the T2 model loads |
| [ppgerard/apriltag-ros-enhanced](https://github.com/ppgerard/apriltag-ros-enhanced) | `master` | the tag detector (package `apriltag_ros`) |
| [PX4/px4_msgs](https://github.com/PX4/px4_msgs) | pinned commit | message definitions; must match the flashed firmware |

## Build and test

```
colcon build --packages-select tiltrotor_stsmc_landing
colcon test --packages-select tiltrotor_stsmc_landing && colcon test-result --verbose
```

Do not build with `--symlink-install` if you swap the installed configuration
files for experiments: with symlinks, the swap writes into the tracked sources.

The seven suites in `test/` (six on `main`, plus the INDI law here) are ROS-free and run in seconds without a simulator:
reaching law and terminal surface, reference-rate filter, external-force
observer, reference model, contact detector, and the relative-state filter with
the rangefinder geometry and the tag-loss ladder.

## Branches

- `main`: the thesis code.
- `indi-controller`: an incremental nonlinear dynamic inversion (INDI) attitude
  law added after the thesis (`controller_type:=indi`), used as a baseline in
  later work.

## Credits and licence

This package started as a fork of `px4-offboard-lowlevel` by the SMART Research
Group, Saxion University of Applied Sciences (Ayham Alharbat et al.), whose
offboard direct-actuator interface and x500 support it keeps. BSD 3-Clause
licence, see `LICENSE`.
