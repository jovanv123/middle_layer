# Why the policy falls in the middle layer (and what fixes it)

**Short answer:** the policy needs the **torso linear velocity** (observation 0–2), and the
controller has no sensor or estimator for it, so it is fed as 0. With 0 the robot falls within
1–6 s. With the true velocity, the **same stack** (controller, ONNX, observation building, sim)
stands and walks. Everything else checked out.

Investigated on 2026-12-04 with `robust_v1` (`models/policy.onnx`, `models/env_cfg.json`).

## 1. The full stack with and without the velocity

`tools/sim_experiment.py` launches the stack headless in MuJoCo, sends `Start` and watches the
torso tilt. The controller reads velocity and contacts from the URDF sensor `base_state`, like
the IMU. `ground_truth_estimate:=true` makes `SimSystem` fill it with the **true** values (a
perfect estimator); otherwise they are 0.

| Command | velocity + contacts = 0 (today) | true velocity + contacts |
|---|---|---|
| 0 m/s | falls after 5.4 s | **up for 15 s** |
| 1 m/s | falls after 1.0 s | **up for 15 s** |

So the pipeline works; only the missing input makes it fall.

## 2. The observation matches the training env

The controller publishes the observation it feeds the policy on `/policy_controller/debug/observation`;
the sim publishes what the training env observes in the same state on
`/forrest_sim/ground_truth/observation`. Largest difference over the first second (1 m/s, true
estimate):

| lin_vel | ang_vel | gravity | command | joint_pos | joint_vel | contacts |
|---|---|---|---|---|---|---|
| 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |

Without the estimate, only `lin_vel` and `contacts` differ (as expected). Occasional larger
differences in other runs come from the one-step offset between the two topics during impacts,
not from wrong values. (`prev_action` can't be compared this way: the sim only sees the targets
after clipping, the policy sees the raw action.)

Also checked against the env: action joint order, `default_pos`, `action_scale`,
`obs_joint_offset`, observation joint order, `dt` = 0.02 s, gait frequency formula, projected
gravity (6 quaternions), and the sim step time (2.6 ms per 20 ms step, so real time is no problem).

## 3. Which inputs matter (training env, no ROS)

Same test directly in the training env, replacing inputs:

| Command | all inputs | lin_vel = 0 | contacts = 0 | both = 0 |
|---|---|---|---|---|
| 0 m/s | up 8 s | falls 2.8 s | up 8 s | falls 3.0 s |
| 1 m/s | up 8 s | falls 1.6 s | up 8 s | falls 2.3 s |

Contacts alone barely matter; the velocity is essential.

**The `action_clip: 3.0` is not the cause:** up at 0 and 1 m/s with and without it. The knee
flexor outputs raw actions up to ~17 (scale 3.54 rad → 60 rad), but MuJoCo clamps every target
to its `ctrlrange` of ±π, so the clip never matters there.

## 4. Can a realistic estimate replace it?

Training added noise ±0.25 m/s and a bias up to 0.1 m/s to `lin_vel`, so the policy tolerates
roughly **0.3 m/s** of error. Tried in the training env:

| Estimate | 0 m/s | 0.5 m/s | 1 m/s | error vs truth |
|---|---|---|---|---|
| zero | falls 2.8 s | | falls 1.6 s | |
| = command (vx, 0, 0) | falls 2.8 s | | falls 1.4 s | |
| leg odometry, contacts from sensors | falls 14.7 s | falls 11.4 s | up 30 s | mean 0.4–0.5, max ~2 m/s |
| leg odometry, lowest foot = stance | falls 6.6 s | | falls 5.7 s | |

*Leg odometry:* a foot on the ground is still, so the torso velocity (body frame) is
`v = -(dr/dt + ω × r)`, with `r` the stance foot position from joint kinematics (encoders) and `ω`
from the gyro, low-pass filtered. It needs foot contact sensing (guessing the stance foot is much
worse) and is about twice as noisy as training allowed.

## 5. What to do

1. **A proper velocity estimator** (recommended first): leg odometry fused with the IMU
   accelerometer in a Kalman filter, the standard approach on legged robots. Target error ≲ 0.3 m/s.
   It should fill the `base_state` state interfaces (`linear_velocity.*`, `contact.*`): inside
   `ForrestSystem::read()`, or as a chainable controller that exports them. The policy controller
   reads them already and doesn't change. Develop and test it in the sim against
   `/forrest_sim/ground_truth/base_twist`.
2. **Or retrain** without `lin_vel` (and contacts) in the actor's observation, keeping it only in
   the critic. Then nothing has to be estimated. Common for sim-to-real, but costs training time
   and may walk a bit worse.
3. **Either way, for the real robot:** clamp the joint targets to ±π (the sim's `ctrlrange`) in
   the controller or the drives. The policy commands far beyond that for the knee flexors, and only
   MuJoCo's clamp keeps it sane in the sim.

## Reproduce

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export FORREST_SIM_PYTHON=~/Documents/RoboTUM/.venvs/forrest-monorepo/bin/python
python3 tools/sim_experiment.py --seconds 15 --cmd-vx 1.0                          # falls
python3 tools/sim_experiment.py --seconds 15 --cmd-vx 1.0 --ground-truth-estimate  # walks

# or interactively, in the viewer:
ros2 launch forrest_bringup forrest.launch.py sim:=true ground_truth_estimate:=true
```

The tables in sections 3 and 4 came from one-off scripts against the training env
(`forrest_mujoco.rl.env.ForrestEnv` with `load_actor`); they are not in the repo.
