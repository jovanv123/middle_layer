# forrest_controllers

ros2_control controller `forrest_controllers/PolicyController` and its safety state machine.

**Every cycle (`update`)**: read state interfaces → `RobotState` → observation → ONNX policy →
`targets = default_pos + action_scale * clamp(action)` → position command interfaces.

**Lifecycle**
- `on_init`: declares parameters.
- `on_configure`: reads and validates them (`controllers.yaml`), loads the policy.
- activation: the controller manager connects the interfaces listed by
  `state_interface_configuration()` (20 joints × position/velocity, IMU orientation and
  angular velocity: 47) and `command_interface_configuration()` (8 joint positions).
- `on_activate`: checks the interface counts, holds the current position, resets the policy memory.

**State machine** (`state_machine.hpp`): `Init → Homing → Stand → Policy`, any → `Damp`/`Fault`.
The policy only runs in `Policy`; every other mode keeps the last targets. A non-finite policy
output is never written and raises `LimitViolation`. The transition table is still a TODO.

Parameters: see `forrest_bringup/config/controllers.yaml`. `model_path` accepts
`package://<pkg>/<path>` or an absolute path.
