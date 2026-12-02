# Forrest middle layer

ROS 2 (Jazzy) + ros2_control stack that runs Forrest's trained RL locomotion policy on the robot.
Every control cycle (50 Hz) it reads the sensors, builds the policy observation, runs the ONNX
policy and writes **joint position targets**. The drives run the PD loop; there is no torque
control in here.

```
 hardware (drives, IMU)
        │ read()                                       ▲ write()
        ▼                                              │
 forrest_hardware ── state interfaces ──►  forrest_controllers ── command interfaces (position)
                                           │  read sensors → observation → policy → targets
                                           ▼
                                     forrest_core (observation builder + ONNX policy, no ROS)
```

## Packages

| Package | What it is |
|---|---|
| [`forrest_core`](src/forrest_core) | Plain C++ library: observation layout, gait clock, ONNX Runtime policy wrapper. No ROS. |
| [`forrest_hardware`](src/forrest_hardware) | ros2_control hardware plugin (bus ↔ joint space, hip differential). Work in progress. |
| [`forrest_controllers`](src/forrest_controllers) | ros2_control controller that runs the policy, plus the safety state machine. |
| [`forrest_bringup`](src/forrest_bringup) | URDF with the `<ros2_control>` labels, controller config, launch file. |

Other folders: `models/` (the policy `policy.onnx` and its `golden.csv` test data),
`tools/` (ONNX Runtime installer, policy export script).

## Installation

Requirements: Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html), `curl`, `python3`.

```bash
git clone <this repo> middle_layer && cd middle_layer
source /opt/ros/jazzy/setup.bash

# 1. ROS dependencies (ros2_control, controllers, ...)
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y

# 2. ONNX Runtime (prebuilt, into third_party/; not tracked by git)
tools/install_onnxruntime.sh

# 3. Build and test
colcon build
colcon test && colcon test-result --verbose
```

## Run

```bash
source install/setup.bash
ros2 launch forrest_bringup forrest.launch.py
```

This starts the robot with **mock hardware** (`mock_components/GenericSystem`: commands are echoed
back as measured positions) and activates `joint_state_broadcaster`, `imu_sensor_broadcaster` and
`policy_controller`. Check with:

```bash
ros2 control list_controllers          # all three: active
ros2 control list_hardware_interfaces  # the 8 position commands: [claimed]
ros2 topic echo /joint_states
```

The policy controller starts in `Init` and holds the current pose. The policy only runs in
`Policy` mode, which needs the state machine transitions (not implemented yet, see below).

## Updating the policy

```bash
<python with forrest_mujoco installed> tools/export_policy.py <path>/policies/<name>
colcon build --packages-select forrest_core   # installs the new models/policy.onnx
```

`export_policy.py` writes `models/policy.onnx` and `models/golden.csv`; the `forrest_core` test
checks that ONNX Runtime reproduces PyTorch's outputs.

## Status

Working: policy inference (golden test passes), observation building, controller lifecycle and
interface wiring on mock hardware.

Open (marked `TODO` in the code):
- `GaitClock` and `projected_gravity` (`forrest_core/src/observation.cpp`)
- state machine transition table, `cmd_vel` input, operator events (`forrest_controllers`)
- `ForrestSystem` and the hip transmission (`forrest_hardware`)
- no sensor for torso linear velocity and foot contacts yet: they are fed as 0

## Code style

`.clang-format` (Google style, 100 columns). Format with your IDE or `clang-format -i <file>`.
