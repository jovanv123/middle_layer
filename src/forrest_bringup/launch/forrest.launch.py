"""Forrest middle layer: ros2_control with the policy controller, on mock hardware or in MuJoCo.

  ros2 launch forrest_bringup forrest.launch.py              # mock hardware
  ros2 launch forrest_bringup forrest.launch.py sim:=true    # MuJoCo (needs forrest_mujoco, see forrest_sim)
"""

import os

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def is_true(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ("true", "1", "yes")


def launch_setup(context):
    share = get_package_share_directory("forrest_bringup")
    sim = is_true(context, "sim")
    robot_description = xacro.process_file(
        os.path.join(share, "urdf", "forrest.urdf.xacro"),
        mappings={"hardware": "sim" if sim else "mock",
                  "ground_truth_estimate": "true" if is_true(context, "ground_truth_estimate") else "false"},
    ).toxml()
    controllers_yaml = os.path.join(share, "config", "controllers.yaml")

    # In the sim, the controller manager runs on the simulator's /clock: one update per physics step.
    sim_time = sim and is_true(context, "sim_time")
    time_params = [{"use_sim_time": True}] if sim_time else []

    actions = []
    if sim:
        bridge = os.path.join(get_package_prefix("forrest_sim"), "lib", "forrest_sim", "sim_bridge.py")
        cmd = [LaunchConfiguration("sim_python").perform(context), bridge,
               "--env-cfg-dir", LaunchConfiguration("sim_env_cfg_dir").perform(context)]
        if is_true(context, "headless"):
            cmd.append("--headless")
        cmd += ["--cmd-vx", LaunchConfiguration("cmd_vx").perform(context),
                "--sensor-noise", LaunchConfiguration("sensor_noise").perform(context)]
        if sim_time:
            cmd.append("--publish-clock")
        actions.append(ExecuteProcess(cmd=cmd, output="screen", name="sim_bridge"))

    actions += [
        # Publishes the URDF on /robot_description (+ TF); controller_manager reads it from there.
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}, *time_params]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers_yaml, *time_params], output="screen"),
        # In sim the hardware waits for the simulator before it activates; the spawner waits too.
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "imu_sensor_broadcaster", "policy_controller",
                        "--controller-manager-timeout", "180"]),
    ]
    return actions


def generate_launch_description():
    models = os.path.join(get_package_share_directory("forrest_core"), "models")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false", description="run in MuJoCo instead of mock hardware"),
        DeclareLaunchArgument("headless", default_value="false", description="sim without the viewer"),
        DeclareLaunchArgument("sim_time", default_value="true",
                              description="sim: run the controller manager on the simulator's /clock"),
        DeclareLaunchArgument("sensor_noise", default_value="0.0",
                              description="sim: sensor noise, multiple of the training levels (1.0 = as trained)"),
        DeclareLaunchArgument("cmd_vx", default_value="0.0", description="sim: initial forward speed command [m/s]"),
        DeclareLaunchArgument("ground_truth_estimate", default_value="false",
                              description="sim: feed the true body velocity and foot contacts to the controller"),
        DeclareLaunchArgument(
            "sim_python", default_value=EnvironmentVariable("FORREST_SIM_PYTHON", default_value="python3"),
            description="Python with forrest_mujoco installed (default: $FORREST_SIM_PYTHON, else python3)"),
        DeclareLaunchArgument("sim_env_cfg_dir", default_value=models,
                              description="folder with the policy's env_cfg.json"),
        OpaqueFunction(function=launch_setup),
    ])
