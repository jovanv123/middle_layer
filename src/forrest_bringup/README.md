# forrest_bringup

Configuration and launch files; nothing to compile.

- **`urdf/forrest.urdf`**: the robot model plus the `<ros2_control>` block that labels what the
  hardware provides: 8 actuated joints (position command; position + velocity state), 12 passive
  observed joints (state only) and the `imu` sensor. Currently uses mock hardware; switch the
  `<plugin>` to `forrest_hardware/ForrestSystem` for the real robot.
  `ros2_control.example.xml` explains the labeling.
- **`config/controllers.yaml`**: controller manager (50 Hz), broadcasters, and the policy
  controller's parameters: joint orders, action scales, default pose, gait frequency, model path.
  The joint orders must match the ones the policy was trained with.
- **`launch/forrest.launch.py`**: `robot_state_publisher`, `ros2_control_node` and spawners for
  `joint_state_broadcaster`, `imu_sensor_broadcaster` and `policy_controller`.

```bash
ros2 launch forrest_bringup forrest.launch.py
```
