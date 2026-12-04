# Forrest middle layer

This repository is the layer between Forrest's trained walking policy and the robot. It is a ROS 2
Jazzy workspace built on ros2_control. Fifty times a second it reads the sensors, turns them into
the observation the policy was trained on, runs the policy (an ONNX network) and sends the
resulting joint position targets to the drives. The drives do the actual position control, so
there is no torque control in here.

The same code runs against three kinds of hardware: a mock that just echoes commands back (for
quick checks), a MuJoCo simulation of the robot, and eventually the real robot. Which one is used
is decided at launch time; the controller doesn't know the difference.

## What is in here

The work is split into five ROS packages under `src/`. `forrest_core` is a plain C++ library
without any ROS in it: it knows the layout of the policy's observation, keeps the gait clock and
wraps ONNX Runtime to run the network. `forrest_controllers` contains the ros2_control controller
that uses that library every cycle, together with a small state machine for starting, stopping and
fault handling. `forrest_hardware` will become the plugin that talks to the real drives and IMU; it
is still a set of stubs. `forrest_sim` is the plugin plus a Python bridge that puts the MuJoCo
simulation in place of the hardware. `forrest_bringup` holds the robot description (URDF), the
controller configuration and the launch file that ties everything together. Each package has its
own README with more detail.

Outside `src/`, the `models/` folder contains the exported policy (`policy.onnx`), test data that
checks the export (`golden.csv`) and the configuration of the simulator the policy was trained in
(`env_cfg.json`). The `tools/` folder has the scripts to install ONNX Runtime, to export a new
policy and to run a quick automated test in the simulator.

## Installation

You need Ubuntu 24.04 with ROS 2 Jazzy installed. Clone the repository, install the ROS
dependencies with rosdep, download ONNX Runtime with the included script (it goes into
`third_party/`, which git ignores), then build and run the tests:

```bash
git clone -b jovan https://github.com/jovanv123/middle_layer.git && cd middle_layer
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y
tools/install_onnxruntime.sh
colcon build
colcon test && colcon test-result --verbose
```

That is enough to run everything on mock hardware.

### Setting up the simulation

The simulation is not a separate copy of the robot model. It runs the exact simulator the policy
was trained in, which lives in the Forrest monorepo (`The-RoboTUM/Forrest`, private to RoboTUM
members). So you need a checkout of that repository and its Python environment. A normal CPU is
enough; you don't need a GPU.

Clone the monorepo next to this one and set up its virtual environment as its own README
describes. Two things matter here. The environment has to use Python 3.12, because the bridge
imports both the simulator and ROS Jazzy's Python libraries, and those are built for 3.12 (this is
the default `python3` on Ubuntu 24.04). And the packages have to be installed in editable mode
(`-e`), because the simulator configuration refers to model files inside that checkout.

```bash
git clone https://github.com/The-RoboTUM/Forrest.git monorepo && cd monorepo
python3 -m venv .venv && source .venv/bin/activate
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install -e "./tendons[viz]" -e "./mujoco[mesh,dev]"
forrest-decimate-meshes
deactivate && cd ..
```

Then tell the launch file which Python to use. It's easiest to put this line in your `~/.bashrc`:

```bash
export FORREST_SIM_PYTHON=$HOME/<path>/monorepo/.venv/bin/python
```

To check that it all works without opening a window, run the automated test from the
`middle_layer` folder. It starts the whole stack, lets the robot walk at 1 m/s for 15 seconds and
should report that it stayed up:

```bash
source install/setup.bash
python3 tools/sim_experiment.py --seconds 15 --cmd-vx 1.0 --ground-truth-estimate
```

## Running it

On mock hardware:

```bash
source install/setup.bash
ros2 launch forrest_bringup forrest.launch.py
```

This starts the controller manager with the mock hardware and activates three controllers: the
joint state broadcaster, the IMU broadcaster and the policy controller. `ros2 control
list_controllers` should show all three as active. The policy controller starts in its `Init` mode
and simply holds the current pose until it receives a `Start` event:

```bash
ros2 topic pub --once /policy_controller/event std_msgs/msg/String "data: Start"
```

In the simulation:

```bash
ros2 launch forrest_bringup forrest.launch.py sim:=true ground_truth_estimate:=true
```

A MuJoCo window opens with the robot paused in its start pose. Once the terminal shows the
controllers as active, click into the window and press `S` to start; the arrow keys change the
speed and turning command. The `forrest_sim` README lists all keys.

The launch file takes a few more arguments in simulation. `ground_truth_estimate:=true` gives the
controller the robot's true torso velocity and foot contacts; without it those values are zero,
which is the situation on the real robot today (see "Status" below for why that matters).
`sensor_noise:=1.0` adds the same sensor noise the policy saw during training (`2.0` doubles it).
`headless:=true` runs without the window, in which case you send events with `ros2 topic pub` as
above. `cmd_vx:=1.0` starts with a forward speed command. Finally, by default the controller runs
on the simulator's clock, so it does exactly one update per simulated step even if the simulation
runs slower than real time; `sim_time:=false` switches back to the wall clock.

## Updating the policy

When a new policy is trained, export it from its folder in the monorepo with the simulator's
Python and rebuild:

```bash
$FORREST_SIM_PYTHON tools/export_policy.py <monorepo>/mujoco/policies/<name>
colcon build
```

The export writes the network, the test data and the simulator configuration into `models/`. The
`forrest_core` test then checks that ONNX Runtime gives the same outputs as PyTorch. If the new
policy uses a different observation layout or different joint scales, `controllers.yaml` has to be
updated as well.

## Status

The whole loop works: the observation matches the training simulator exactly, the policy runs, the
state machine reacts to events and speed commands, and in the simulation the robot stands and walks
through this stack.

The main open problem is the torso's linear velocity. The policy uses it as an input, but no sensor
measures it directly, and there is no estimator for it yet, so it is fed as zero. With zero the
robot falls within a few seconds; with the true value (`ground_truth_estimate:=true`) the same
stack walks fine, also with training-level sensor noise. Either someone writes a velocity estimator
(usually leg odometry combined with the IMU in a Kalman filter) that fills the `base_state` sensor,
or the policy is retrained without that input.

Also still to do: the Homing and Stand ramps in the controller, tests for the observation code, and
the real hardware plugin with the hip transmission.

## Code style

The C++ code follows the `.clang-format` in the repository root (Google style, 100 columns). Format
with your editor or `clang-format -i <file>`.
