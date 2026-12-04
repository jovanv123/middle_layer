#!/usr/bin/env python3
"""MuJoCo simulation of Forrest for the middle layer, with operator buttons in the viewer.

Runs the training simulator (forrest_mujoco's ForrestEnv / WarpSim, configured from the policy's
env_cfg.json) but does NOT run the policy: the joint position targets come from ros2_control
(forrest_sim/SimSystem) over ROS topics, and the sensor data goes back the same way.

Topics (prefix --topic-prefix, default /forrest_sim):
  <prefix>/joint_states        out  sensor_msgs/JointState   the 20 observed joints (position, velocity)
  <prefix>/imu                 out  sensor_msgs/Imu          torso orientation + body-frame angular velocity
  <prefix>/joint_commands      in   sensor_msgs/JointState   position targets for the 8 actuated joints
  <prefix>/ground_truth/base_twist     out  geometry_msgs/TwistStamped  body-frame linear/angular velocity
  <prefix>/ground_truth/foot_contacts  out  std_msgs/Float64MultiArray  [left, right] 1.0 = contact
  <controller>/event           in+out  std_msgs/String       operator events (keys below publish them)
  <controller>/cmd_vel         out  geometry_msgs/Twist      velocity command (arrow keys)
  /clock                       out  rosgraph_msgs/Clock      sim time, +dt per loop (only with --publish-clock);
                                   it also ticks while paused, so the controller manager keeps running
  <prefix>/ground_truth/observation  out  std_msgs/Float32MultiArray  what the training env would
                                   observe now (clock = 0), to compare with <controller>/debug/observation

Keys in the viewer:
  S  Start (also starts the physics)     G  EnablePolicy      H  DisablePolicy
  Space  EStop                           X  Reset event: Fault / Damp -> Init (does NOT move the robot)
  Backspace  robot back to the start pose, paused, controller back to Init (S to start again)
  P  pause / resume physics              Up/Down  forward speed +-0.2 m/s
  Left/Right  yaw rate +-0.1 rad/s       C  zero the velocity command
(Most letters also toggle a MuJoCo rendering flag; press again to toggle it back.)

Needs forrest_mujoco (the monorepo's MuJoCo package) in the Python that runs this script.
"""

from __future__ import annotations

import argparse
import math
import queue
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray, Float64MultiArray, String

try:
    import mujoco
    import mujoco.viewer
    import torch
    from forrest_mujoco.rl.checkpoint import load_env_cfg
    from forrest_mujoco.rl.env import ACTION_JOINTS, ForrestEnv
except ImportError as e:  # pragma: no cover
    raise SystemExit(
        f"{e}\nsim_bridge.py needs forrest_mujoco: run it with the monorepo's Python "
        "(launch argument sim_python:=<venv>/bin/python)."
    ) from e

GLFW = {"space": 32, "backspace": 259, "right": 262, "left": 263, "down": 264, "up": 265}
KEY_EVENTS = {ord("S"): "Start", ord("G"): "EnablePolicy", ord("H"): "DisablePolicy",
              GLFW["space"]: "EStop", ord("X"): "Reset"}


def make_env(cfg_dir: Path) -> ForrestEnv:
    """The robot exactly as trained, minus training-only randomization (like forrest-view)."""
    cfg, _ = load_env_cfg(cfg_dir)
    cfg.num_envs, cfg.obs_noise, cfg.curriculum = 1, False, False
    cfg.base_com_range = (0.0, 0.0, 0.0)
    cfg.sim2real_spread = 0.0  # the expected robot: means of the sim2real distributions
    cfg.episode_length_s = 1e6
    print(f"model {cfg.model}\nprofile {cfg.profile}", flush=True)
    return ForrestEnv(cfg, device="cpu")


class Bridge:
    def __init__(self, args: argparse.Namespace) -> None:
        self.env = make_env(Path(args.env_cfg_dir))
        self.sim = self.env.sim
        self.default_targets = self.env.default_targets.clone()
        self.targets = self.default_targets.clone()
        self.lock = threading.Lock()  # guards self.targets and self.paused
        self.paused = not args.start_running
        self.cmd = [args.cmd_vx, 0.0]  # vx [m/s], yaw rate [rad/s]
        self.actions: queue.Queue = queue.Queue()  # key presses, handled in the main loop
        self.fallen = False
        self.sim_time_ns = 0  # advances by dt every loop, paused or not
        self.dt_ns = round(self.env.dt * 1e9)

        self.node = rclpy.create_node("forrest_sim_bridge")
        p, c = args.topic_prefix, args.controller
        self.pub_joints = self.node.create_publisher(JointState, f"{p}/joint_states", qos_profile_sensor_data)
        self.pub_imu = self.node.create_publisher(Imu, f"{p}/imu", qos_profile_sensor_data)
        self.pub_twist = self.node.create_publisher(TwistStamped, f"{p}/ground_truth/base_twist", 10)
        self.pub_contacts = self.node.create_publisher(Float64MultiArray, f"{p}/ground_truth/foot_contacts", 10)
        self.pub_event = self.node.create_publisher(String, f"{c}/event", 10)
        self.pub_cmd = self.node.create_publisher(Twist, f"{c}/cmd_vel", 10)
        self.pub_obs = self.node.create_publisher(Float32MultiArray, f"{p}/ground_truth/observation", 10)
        self.pub_clock = self.node.create_publisher(Clock, "/clock", 10) if args.publish_clock else None
        self.node.create_subscription(JointState, f"{p}/joint_commands", self.on_commands, qos_profile_sensor_data)
        self.node.create_subscription(String, f"{c}/event", self.on_event, 10)
        self.node.create_timer(0.1, self.publish_cmd)
        self.act_index = {n: i for i, n in enumerate(ACTION_JOINTS)}
        self.place_at_start()

    # --- ROS callbacks (executor thread) ---------------------------------------------------
    def on_commands(self, msg: JointState) -> None:
        with self.lock:
            if self.paused:
                return  # keep the start-pose targets; the controller's take over once running
            for name, pos in zip(msg.name, msg.position):
                i = self.act_index.get(name)
                if i is not None and math.isfinite(pos):
                    self.targets[i] = pos

    def on_event(self, msg: String) -> None:
        if msg.data == "Start":  # from the S key or from a terminal
            with self.lock:
                if self.paused:
                    print("physics running", flush=True)
                self.paused = False

    def publish_cmd(self) -> None:
        t = Twist()
        t.linear.x, t.angular.z = self.cmd
        self.pub_cmd.publish(t)

    # --- viewer keys (viewer thread) -------------------------------------------------------
    def on_key(self, key: int) -> None:
        self.actions.put(key)

    def handle_key(self, key: int) -> None:
        if key in KEY_EVENTS:
            self.send_event(KEY_EVENTS[key])
        elif key == GLFW["backspace"]:
            self.reset_robot()
            # Send the new state first, so the controller latches the start pose, not the fallen one.
            self.publish_state()
            # Back to Init from any mode: DisablePolicy from Policy, Reset from Fault / Damp.
            self.send_event("DisablePolicy")
            self.send_event("Reset")
        elif key == ord("P"):
            with self.lock:
                self.paused = not self.paused
            print("paused" if self.paused else "physics running", flush=True)
        elif key in (GLFW["up"], GLFW["down"]):
            self.cmd[0] = min(max(self.cmd[0] + (0.2 if key == GLFW["up"] else -0.2), -1.0), 5.0)
            print(f"command vx {self.cmd[0]:.1f} m/s, yaw rate {self.cmd[1]:.1f} rad/s", flush=True)
        elif key in (GLFW["left"], GLFW["right"]):
            self.cmd[1] = min(max(self.cmd[1] + (0.1 if key == GLFW["left"] else -0.1), -0.5), 0.5)
            print(f"command vx {self.cmd[0]:.1f} m/s, yaw rate {self.cmd[1]:.1f} rad/s", flush=True)
        elif key == ord("C"):
            self.cmd = [0.0, 0.0]
            print("command zeroed", flush=True)

    def send_event(self, name: str) -> None:
        self.pub_event.publish(String(data=name))
        print(f"event: {name}", flush=True)

    # --- simulation (main thread) ----------------------------------------------------------
    def place_at_start(self) -> None:
        """The training start pose, but at the origin facing +x (training randomizes x, y, yaw)."""
        self.sim.qpos[0, :7] = self.env.q0[:7]
        self.sim.qvel[0] = 0.0
        self.sim.forward()

    def reset_robot(self) -> None:
        self.env._reset(torch.arange(1))
        self.place_at_start()
        with self.lock:
            self.targets = self.default_targets.clone()
            self.paused = True
        self.fallen = False
        print("robot reset to the start pose, paused (S to start)", flush=True)

    def step(self) -> None:
        with self.lock:
            paused, targets = self.paused, self.targets.clone()
        if paused:
            return
        self.sim.ctrl[:, self.env.act_ids] = targets
        self.sim.ctrl[:, self.env.pant_ids] = 0.0
        self.sim.step()

    def sim_stamp(self) -> Time:
        return Time(sec=self.sim_time_ns // 1_000_000_000, nanosec=self.sim_time_ns % 1_000_000_000)

    def tick_clock(self) -> None:
        """Advance sim time by one control step and publish it (after the new state is out)."""
        self.sim_time_ns += self.dt_ns
        if self.pub_clock:
            self.pub_clock.publish(Clock(clock=self.sim_stamp()))

    def publish_state(self) -> tuple[float, float]:
        env, sim = self.env, self.sim
        stamp = self.sim_stamp() if self.pub_clock else self.node.get_clock().now().to_msg()
        quat, lin_b, ang_b, _ = env._base_state()
        q = sim.qpos[0, env.obs_qadr].tolist()
        qd = sim.qvel[0, env.obs_dadr].tolist()

        js = JointState()
        js.header.stamp = stamp
        js.name, js.position, js.velocity = list(env.obs_joint_names), q, qd
        self.pub_joints.publish(js)

        w, x, y, z = quat[0].tolist()
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "base_assy_v2_1"
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = x, y, z, w
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = ang_b[0].tolist()
        self.pub_imu.publish(imu)

        tw = TwistStamped()
        tw.header.stamp, tw.header.frame_id = stamp, "base_assy_v2_1"
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = lin_b[0].tolist()
        tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z = ang_b[0].tolist()
        self.pub_twist.publish(tw)

        feet, base_contact = env._foot_contacts()
        contacts = Float64MultiArray(data=[float(v) for v in feet[0].tolist()])
        self.pub_contacts.publish(contacts)

        # What the training env would observe in this state (its own clock and prev action aside).
        with self.lock:
            targets = self.targets.clone()
        env.commands[0, :] = torch.tensor([self.cmd[0], 0.0, self.cmd[1]])
        env.actions[0] = (targets - env.default_targets) / env.action_scale.flatten()
        env.prev_contact[0] = feet[0]
        env.phase[0] = 0.0
        self.pub_obs.publish(Float32MultiArray(data=env._observations()["policy"][0].tolist()))

        height = float(sim.qpos[0, 2]) - env.floor_z
        if (bool(base_contact[0]) or height < env.c.base_too_low) and not self.fallen:
            self.fallen = True
            print(f"robot fell (base height {height:.2f} m): Backspace to reset", flush=True)
        return height, float(lin_b[0, 0])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--env-cfg-dir", required=True, help="folder with the policy's env_cfg.json")
    ap.add_argument("--topic-prefix", default="/forrest_sim")
    ap.add_argument("--controller", default="/policy_controller", help="namespace of the event/cmd_vel topics")
    ap.add_argument("--headless", action="store_true", help="no viewer (events then only via topics)")
    ap.add_argument("--start-running", action="store_true", help="don't wait for Start to run the physics")
    ap.add_argument("--publish-clock", action="store_true",
                    help="publish /clock (sim time) for nodes with use_sim_time")
    ap.add_argument("--cmd-vx", type=float, default=0.0, help="initial forward speed command [m/s]")
    args, _ = ap.parse_known_args()  # ignore the --ros-args that launch appends

    rclpy.init()
    bridge = Bridge(args)
    executor = SingleThreadedExecutor()
    executor.add_node(bridge.node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    print(__doc__.split("Keys in the viewer:")[1].split("Needs")[0], flush=True)
    print("paused at the start pose: S (or the Start event) starts the physics", flush=True)

    m = bridge.sim.mjm
    d = mujoco.MjData(m)
    m.geom_rgba[m.geom_group == 2, 3] = 0.0  # hide the collision geoms, like forrest-view
    dt = bridge.env.dt
    last_print = 0.0

    def loop_once(viewer=None) -> None:
        nonlocal last_print
        t0 = time.time()
        while not bridge.actions.empty():
            bridge.handle_key(bridge.actions.get())
        bridge.step()
        height, vx = bridge.publish_state()
        bridge.tick_clock()
        if viewer is not None:
            with viewer.lock():
                d.qpos[:] = bridge.sim.qpos[0].numpy()
                d.qvel[:] = bridge.sim.qvel[0].numpy()
                mujoco.mj_forward(m, d)
            viewer.sync()
        if time.time() - last_print > 2.0 and not bridge.paused:
            last_print = time.time()
            print(f"height {height:.2f} m | forward speed {vx:.2f} m/s | command {bridge.cmd[0]:.1f} m/s",
                  flush=True)
        time.sleep(max(0.0, dt - (time.time() - t0)))

    try:
        if args.headless:
            while rclpy.ok():
                loop_once()
        else:
            with mujoco.viewer.launch_passive(m, d, key_callback=bridge.on_key) as viewer:
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                viewer.cam.trackbodyid = 1
                viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 4.0, -15.0, 90.0
                while viewer.is_running() and rclpy.ok():
                    loop_once(viewer)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        bridge.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
