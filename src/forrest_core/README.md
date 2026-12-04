# forrest_core

A small C++17 library with no ROS in it. It holds everything that is specific to the trained policy
but independent of how the robot is connected, so the controller and the tests can share it.

`observation.hpp` defines the 64-number observation the policy expects and how it is laid out. It
has to match the training simulator exactly: torso linear and angular velocity, the projected
gravity vector, the speed command, the 20 joint positions and velocities, the previous action, the
gait clock and the two foot contacts. `RobotState` is the sensor data the controller collects each
cycle, `GaitClock` keeps the walking phase, and `ObservationBuilder` combines all of it into one
observation.

`policy.hpp` wraps ONNX Runtime. It loads `policy.onnx` once and then turns an observation into the
eight raw actions. ONNX Runtime itself is only used inside `policy.cpp`, so nothing else in the
workspace has to know about it.

The library finds ONNX Runtime in `third_party/onnxruntime` at the repository root, which is where
`tools/install_onnxruntime.sh` puts it. If you have it somewhere else, pass
`--cmake-args -DONNXRUNTIME_ROOT=<path>` to colcon. The package also installs the policy files from
`models/`, so the controller can refer to the network as
`package://forrest_core/models/policy.onnx`.

The `test_policy` test feeds every row of `models/golden.csv` through ONNX Runtime and checks that
the result matches what PyTorch computed during export. A test for the observation code is still
missing.
