#pragma once
// ros2_control controller: reads sensors, runs the RL policy, writes joint position targets.

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "forrest_controllers/state_machine.hpp"
#include "forrest_core/observation.hpp"
#include "forrest_core/policy.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/lock_free_queue.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace forrest_controllers {

using JointTargets = std::array<double, forrest_core::kNumActions>;  // [rad], action order

class PolicyController : public controller_interface::ControllerInterface {
 public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

 private:
  forrest_core::RobotState read_robot_state() const;
  // Returns false (targets_ untouched) if the policy output is not finite.
  bool run_policy_step(const forrest_core::RobotState& state, double dt);
  void write_targets();
  void hold_position(const forrest_core::RobotState& state);
  // One-time action when the state machine enters a new mode.
  void on_mode_entered(Mode mode, const forrest_core::RobotState& state);

  // Parameters (controllers.yaml)
  std::vector<std::string> joint_names_;
  std::vector<std::string> obs_joint_names_;
  std::string model_path_;
  std::vector<double> default_pos_;
  std::vector<double> action_scale_;
  double action_clip_ = 0.0;
  std::array<double, forrest_core::kNumObsJoints> obs_joint_offset_{};
  std::string imu_sensor_;
  std::string base_state_sensor_;

  std::unique_ptr<forrest_core::Policy> policy_;
  std::unique_ptr<forrest_core::ObservationBuilder> obs_builder_;
  std::unique_ptr<forrest_core::GaitClock> gait_clock_;
  StateMachine state_machine_;

  // Runtime state
  forrest_core::Action last_action_{};
  JointTargets targets_{};
  // action_to_obs_[k] = index in obs_joint_names_ of action joint k
  std::array<std::size_t, forrest_core::kNumActions> action_to_obs_{};

  Mode prev_mode_ = Mode::Init;

  // Operator input: ~/event (std_msgs/String, an Event name) and ~/cmd_vel (geometry_msgs/Twist).
  // The callbacks run outside the real-time loop and only hand the values over; update() reads
  // them without blocking.
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  realtime_tools::LockFreeSPSCQueue<Event, 16> event_queue_;  // lossless, unlike a box
  realtime_tools::RealtimeThreadSafeBox<forrest_core::Command> cmd_box_;
  forrest_core::Command cmd_{};  // latest command, used by run_policy_step

  // Debug: the observation fed to the policy, on ~/debug/observation (published from the RT loop
  // without blocking; a cycle is skipped if the publisher is busy).
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float32MultiArray>> obs_pub_;
  std_msgs::msg::Float32MultiArray obs_msg_;
};

}  // namespace forrest_controllers
