# forrest_controllers

This package contains `PolicyController`, the ros2_control controller that runs the walking policy,
and the state machine that decides when it is allowed to.

Every control cycle the controller reads the sensor values from its state interfaces, builds the
observation with `forrest_core`, runs the policy and turns the eight actions into joint position
targets (default pose plus action times scale), which it writes to its command interfaces.

The controller follows the usual ros2_control lifecycle. When it is loaded it declares its
parameters. When it is configured it reads them from `forrest_bringup/config/controllers.yaml`,
checks that they make sense and loads the policy. When it is activated, the controller manager
connects it to the hardware's interfaces: 52 state interfaces (position and velocity of the 20
observed joints, IMU orientation and angular velocity, and the `base_state` sensor with torso
velocity and foot contacts) and the eight position commands. On activation the controller checks
that it got all of them, latches the current joint positions as its targets and resets the policy's
memory.

The state machine starts in `Init`. The intended sequence is `Init`, then `Homing` to move slowly
into the start pose, then `Stand`, and finally `Policy`. The homing and standing ramps are not
written yet, so for now a `Start` event goes straight from `Init` to `Policy`. From any mode, an
`EStop` leads to `Damp` and a fault leads to `Fault`; `Reset` brings it back to `Init`. The policy
only runs in `Policy`. Every other mode latches the measured joint positions when it is entered and
holds them. If the policy ever outputs something that isn't a finite number, it is not sent to the
drives and the controller switches to `Fault`. The full transition table is at the top of
`state_machine.cpp`.

Operators talk to the controller over two topics. `~/event` takes the name of an event as a string,
such as `Start`, `EStop` or `Reset`. `~/cmd_vel` takes a speed command (forward, sideways and
turning). Both arrive outside the real-time loop, so they are handed over through a lock-free
queue and a real-time-safe box and picked up at the start of the next cycle. For debugging, the
controller publishes the observation it feeds the policy on `~/debug/observation`.

The parameters are documented in `controllers.yaml`. The model path can be absolute or of the form
`package://<package>/<path>`.
