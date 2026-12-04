# forrest_sim

MuJoCo simulation of Forrest, connected to the real middle-layer stack: the same URDF,
controllers and policy as on the robot, with MuJoCo in place of the hardware.

```
sim_bridge.py (MuJoCo, viewer, keys)  ── /forrest_sim/joint_states, /forrest_sim/imu ──►  SimSystem (ros2_control)
                                      ◄── /forrest_sim/joint_commands ─────────────────   └► policy_controller
   keys ── /policy_controller/event, /policy_controller/cmd_vel ──────────────────────────────►┘
```

- **`scripts/sim_bridge.py`**: runs the **training simulator** (`forrest_mujoco`'s `ForrestEnv`,
  MuJoCo Warp on the CPU, motor model and tendon switching included), configured from the policy's
  `env_cfg.json`, without training randomization. It does **not** run the policy: it applies the
  joint targets it receives and publishes the sensor data, plus ground truth (body velocity, foot
  contacts) under `/forrest_sim/ground_truth/*` for debugging.
- **`SimSystem`** (`forrest_sim/SimSystem`): the ros2_control hardware plugin that turns those
  topics into state interfaces (joints, `imu`, and `base_state` from the ground truth if the URDF
  param `ground_truth_estimate` is true) and the position commands into `/forrest_sim/joint_commands`. It
  waits up to `state_timeout_s` (URDF param) for the simulator before activating.

## Run

The bridge needs `forrest_mujoco` (the monorepo's MuJoCo package, with MuJoCo Warp and torch),
which is not a ROS package. Point the launch file at a Python that has it:

```bash
export FORREST_SIM_PYTHON=~/Documents/RoboTUM/.venvs/forrest-monorepo/bin/python   # or sim_python:=...
ros2 launch forrest_bringup forrest.launch.py sim:=true            # headless:=true for no viewer
```

More launch options: `ground_truth_estimate:=true` fills the `base_state` sensor (torso linear
velocity, foot contacts) with the true values from the sim, a perfect estimator (default: 0); `cmd_vx:=1.0` sets the initial speed
command.

**Sim time** (`sim_time:=true`, the default in sim mode): the bridge publishes `/clock`, +20 ms per
physics step, and `ros2_control_node` and `robot_state_publisher` run with `use_sim_time`. So the
controller does one update per physics step even if the sim runs slower than real time, and
`update()` gets sim time. The clock keeps ticking while the physics is paused, so controllers still
activate and events are still handled. It paces the controller, but isn't strict lockstep: a state
message can occasionally arrive one step late, within the delay the policy was trained with. `tools/sim_experiment.py` runs a whole headless test and reports if the robot fell.

The robot starts paused at the training start pose. Keys in the viewer:

| Key | Does |
|---|---|
| `S` | event `Start` (and starts the physics) |
| `G` / `H` | `EnablePolicy` / `DisablePolicy` |
| `Space` | `EStop` |
| `X` | `Reset` event: Fault / Damp → Init (does **not** move the robot) |
| `Backspace` | robot back to the start pose, paused; controller back to `Init` (then `S`) |
| `P` | pause / resume the physics |
| `↑` `↓` | forward speed command ±0.2 m/s |
| `←` `→` | yaw rate command ±0.1 rad/s |
| `C` | zero the velocity command |

Most letters also toggle a MuJoCo rendering flag; press again to toggle it back. Without the
viewer, send the same events from a terminal:

```bash
ros2 topic pub --once /policy_controller/event std_msgs/msg/String "data: Start"
```

## Known limitation

The policy needs the torso linear velocity (obs 0–2), which the controller does not have yet (no
sensor or estimator), so it is fed as 0 and the robot falls within a few seconds. With
`ground_truth_estimate:=true` it stands and walks. Details: [`POLICY_DEBUG.md`](../../POLICY_DEBUG.md).
