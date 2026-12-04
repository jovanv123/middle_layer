# forrest_sim

This package puts a MuJoCo simulation of Forrest in place of the hardware. Everything above the
hardware stays exactly as it would be on the robot: the same URDF, the same controllers, the same
policy. That makes the simulation a test of the real software, not of a separate copy.

It consists of two parts that talk to each other over ROS topics.

`scripts/sim_bridge.py` runs the physics. It uses the training simulator from the Forrest monorepo,
including the motor model and the tendon switching, and builds the robot from the policy's
`env_cfg.json`, but without the randomization used during training. It does not run the policy
itself. Every 20 ms it applies the joint targets it has received, advances the simulation and
publishes the joint states and IMU data. It also publishes the true torso velocity and foot
contacts, both for the controller (if asked to) and under `/forrest_sim/ground_truth/` for
comparison. The bridge also provides the viewer window and the keyboard controls.

`SimSystem` is the ros2_control hardware plugin on the other side. It subscribes to the bridge's
topics, stores the newest values under a mutex, and copies them into the state interfaces in every
`read()`. In `write()` it sends the controller's position targets back to the bridge. When it is
activated it waits until the simulator is actually sending data, so the controllers never start on
empty values.

## Running it

The bridge needs the monorepo's simulator, which is a Python package and not part of ROS. The main
README explains how to set it up and how to point `FORREST_SIM_PYTHON` at it. Then:

```bash
ros2 launch forrest_bringup forrest.launch.py sim:=true ground_truth_estimate:=true
```

The robot starts paused in the training start pose. Click into the window and press `S` to send
the `Start` event and start the physics. The up and down arrows change the forward speed command
in steps of 0.2 m/s, left and right change the turning rate, and `C` sets the command back to zero.
If the robot falls, press `Backspace`: it puts the robot back into the start pose, pauses the
physics and returns the controller to `Init`, so you can press `S` again. `Space` is an emergency
stop. `X` sends the `Reset` event, which takes the controller out of `Fault` or `Damp` but does not
move the robot. `P` pauses and resumes the physics, and `G` and `H` enable and disable the policy.
Most letter keys also toggle one of MuJoCo's display options, so pressing a key twice undoes that.

Without the window (`headless:=true`) you send the same events from a terminal:

```bash
ros2 topic pub --once /policy_controller/event std_msgs/msg/String "data: Start"
```

## How close it is to the real robot

The simulated sensors are exact by default. `sensor_noise:=1.0` adds noise of the same kind and size
the policy saw in training: small errors on the joint readings, the gyro and the orientation, a
noisy and slightly biased torso velocity, and occasionally a wrong foot contact reading. The
ground-truth topics always stay exact.

The controller runs on the simulator's clock by default. The bridge publishes `/clock`, and the
controller manager does one update for every 20 ms of simulated time, even when the simulation runs
slower than real time. The clock keeps running while the physics is paused, so the controllers can
still start and react to events. It is not strict lockstep, though: now and then a sensor message
arrives one step late. The policy was trained with delays like that, so it doesn't matter.

The one thing that doesn't carry over to the robot is the torso velocity. In the simulation it is
read straight from the physics when `ground_truth_estimate:=true`. On the robot nothing measures it
directly, and without it (the default here) the robot falls after a few seconds.

To test without a window, `tools/sim_experiment.py` starts the whole stack, sends `Start`, and
reports whether the robot stayed up.
