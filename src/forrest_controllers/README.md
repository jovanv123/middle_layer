# forrest_controllers

ros2_control controller `forrest_controllers/PolicyController` and its safety state machine.

**Every cycle (`update`)**: read state interfaces → `RobotState` → observation → ONNX policy →
`targets = default_pos + action_scale * clamp(action)` → position command interfaces.

**Lifecycle**
- `on_init`: declares parameters.
- `on_configure`: reads and validates them (`controllers.yaml`), loads the policy.
- activation: the controller manager connects the interfaces listed by
  `state_interface_configuration()` (20 joints × position/velocity, IMU orientation and
  angular velocity, plus the `base_state` sensor: torso linear velocity and 2 foot contacts: 52) and `command_interface_configuration()` (8 joint positions).
- `on_activate`: checks the interface counts, holds the current position, resets the policy memory.

**State machine** (`state_machine.cpp`, transition table at the top): `Init → Homing → Stand →
Policy`, any → `Damp`/`Fault`; for now `Start` goes straight from `Init` to `Policy`. The policy
only runs in `Policy`; every other mode latches the measured position on entry and holds it.
A non-finite policy output is never written and raises `LimitViolation`.

**Operator input** (topics of the controller node):
- `~/event` (`std_msgs/String`): an event name, e.g. `Start`, `EStop`, `Reset`.
- `~/cmd_vel` (`geometry_msgs/Twist`): `linear.x/y` and `angular.z` → the policy's command.
- out: `~/debug/observation` (`std_msgs/Float32MultiArray`): the 64 values fed to the policy.

The callbacks hand the values to `update()` through a lock-free queue (events) and a
`RealtimeThreadSafeBox` (command), so the real-time loop never blocks.

Parameters: see `forrest_bringup/config/controllers.yaml`. `model_path` accepts
`package://<pkg>/<path>` or an absolute path.
