# forrest_bringup

Configuration and launch files. Nothing in here is compiled.

`urdf/forrest.urdf.xacro` is the robot description. Besides the robot's links and joints, it has a
`<ros2_control>` block that tells ros2_control what the hardware provides: the eight actuated
joints, which take a position command and report position and velocity, the twelve passive joints
that are only measured, the `imu` sensor and the `base_state` sensor (torso velocity and foot
contacts). The file is a xacro file, which is a URDF with arguments and conditions. Its `hardware`
argument chooses the plugin: `mock`, `sim` or `real`. You normally don't set that yourself; the
launch file does. `ros2_control.example.xml` is a short annotated example of how such a block is
written.

`config/controllers.yaml` sets the control rate (50 Hz), lists the controllers, and holds all
parameters of the policy controller: the order of the joints, the action scales, the default pose,
the gait frequency, the sensor names and the path to the network. The joint orders and scales have
to match what the policy was trained with.

`launch/forrest.launch.py` processes the URDF, starts the controller manager and the robot state
publisher, and activates the three controllers. With `sim:=true` it chooses the simulation plugin
and also starts the MuJoCo bridge. The main README explains the arguments.
