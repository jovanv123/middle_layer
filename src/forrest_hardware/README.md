# forrest_hardware

This will be the ros2_control hardware plugin for the real robot, `forrest_hardware/ForrestSystem`.
So far it is only a skeleton.

Its job is to make the robot look like a set of joints to the controllers. In `read()` it will take
the raw values from the bus, convert motor positions and velocities to joint positions and
velocities, and fill the IMU and `base_state` interfaces. In `write()` it will take the joint
position targets, convert them to motor targets and send them out; the drives then do the position
control themselves.

The conversion is not one-to-one at the hip, where two motors together drive the swing and the
lateral motion. That differential lives in `transmission.hpp`. Its ratio and signs are parameters
for now, until they are confirmed with the hardware team. Its round-trip test is disabled until the
implementation exists.

Until this plugin works, the launch file uses the mock hardware or the simulation instead.
