#!/usr/bin/env python3
"""Run the full stack in MuJoCo (headless), send Start, and report whether Forrest stays up.

  python3 tools/sim_experiment.py --seconds 15 --cmd-vx 0.0 [--ground-truth-estimate]

Needs the workspace built and sourced, and FORREST_SIM_PYTHON set (see src/forrest_sim).
Fall = torso tilted more than 60 deg (projected gravity z > -0.5, from the controller's observation).
Also compares the controller's observation (/policy_controller/debug/observation) with what the
training env observes in the same state (/forrest_sim/ground_truth/observation).
"""

import argparse
import os
import signal
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import Float32MultiArray, String
from rclpy.qos import qos_profile_sensor_data

BLOCKS = {"lin_vel": (0, 3), "ang_vel": (3, 6), "gravity": (6, 9), "command": (9, 12),
          "joint_pos": (12, 32), "joint_vel": (32, 52), "prev_action": (52, 60), "contacts": (62, 64)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--cmd-vx", type=float, default=0.0)
    ap.add_argument("--ground-truth-estimate", action="store_true")
    ap.add_argument("--sensor-noise", type=float, default=0.0, help="multiple of the training noise levels")
    args = ap.parse_args()

    launch = ["ros2", "launch", "forrest_bringup", "forrest.launch.py", "sim:=true", "headless:=true",
              f"cmd_vx:={args.cmd_vx}", f"ground_truth_estimate:={str(args.ground_truth_estimate).lower()}",
              f"sensor_noise:={args.sensor_noise}"]
    log = open(os.environ.get("SIM_EXPERIMENT_LOG", "/dev/null"), "w")
    proc = subprocess.Popen(launch, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("sim_experiment")
    ctl, gt = [], []
    node.create_subscription(Float32MultiArray, "/policy_controller/debug/observation",
                             lambda m: ctl.append((time.time(), list(m.data))), qos_profile_sensor_data)
    node.create_subscription(Float32MultiArray, "/forrest_sim/ground_truth/observation",
                             lambda m: gt.append((time.time(), list(m.data))), 10)
    pub = node.create_publisher(String, "/policy_controller/event", 10)
    try:
        # Wait until the controller is active: then the bridge publishes and the spawner has finished.
        t0 = time.time()
        while time.time() - t0 < 120:
            rclpy.spin_once(node, timeout_sec=0.2)
            if gt and subprocess.run(["ros2", "control", "list_controllers"], capture_output=True,
                                     text=True, timeout=10).stdout.count("active") >= 3:
                break
        time.sleep(1.0)
        pub.publish(String(data="Start"))
        t_start = time.time()
        while time.time() - t_start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)

    fall = next((t - t_start for t, o in ctl if o[8] > -0.5), None)
    label = (f"cmd {args.cmd_vx:.1f} m/s, {'TRUE velocity+contacts' if args.ground_truth_estimate else 'velocity+contacts = 0'}"
             f", noise x{args.sensor_noise:g}")
    if not ctl:
        print(f"{label}: no observation from the controller (did it reach Policy?)")
        sys.exit(1)
    print(f"{label}: " + (f"FELL after {fall:.1f} s" if fall is not None else f"UP for {args.seconds:.0f} s"))

    # Observation parity over the first second (before any fall): latest env obs before each controller obs.
    diffs = {k: [] for k in BLOCKS}
    gi = 0
    for t, o in ctl:
        if t - t_start > 1.0:
            break
        while gi + 1 < len(gt) and gt[gi + 1][0] <= t:
            gi += 1
        g = gt[gi][1]
        for k, (a, b) in BLOCKS.items():
            diffs[k].append(max(abs(o[i] - g[i]) for i in range(a, b)))
    print("  max |controller obs - env obs| over the first second:",
          ", ".join(f"{k} {max(v):.3f}" for k, v in diffs.items() if v))


if __name__ == "__main__":
    main()
