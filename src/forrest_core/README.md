# forrest_core

Plain C++17 library (no ROS) shared by the controller and the tests.

- **`observation.hpp`**: the policy's 64-float observation layout (`ObsLayout`, must match the
  training env), `RobotState` (sensor data), `GaitClock`, `ObservationBuilder` (RobotState +
  command + previous action + clock → observation) and `projected_gravity`.
- **`policy.hpp`**: ONNX Runtime wrapper. Loads `policy.onnx` once, `infer(obs)` returns the 8 raw
  actions. ORT stays private to `policy.cpp`.

Installs `models/policy.onnx` to `share/forrest_core/models/`, so the controller can use
`package://forrest_core/models/policy.onnx`.

Depends on ONNX Runtime in `<repo>/third_party/onnxruntime` (`tools/install_onnxruntime.sh`), or
`colcon build --cmake-args -DONNXRUNTIME_ROOT=<path>`.

**Tests:** `test_policy` runs every row of `models/golden.csv` through ONNX Runtime and compares to
the PyTorch outputs. `test_observation` is still stubbed (TODO).
