#pragma once
// ros2_control controller: reads sensors, runs the RL policy, writes joint position targets.

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "forrest_controllers/state_machine.hpp"
#include "forrest_core/observation.hpp"
#include "forrest_core/policy.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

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

  // Parameters (controllers.yaml)
  std::vector<std::string> joint_names_;      // action order (ACTION_JOINTS)
  std::vector<std::string> obs_joint_names_;  // observation order (MuJoCo model order)
  std::string model_path_;
  std::vector<double> default_pos_;   // [rad]
  std::vector<double> action_scale_;  // [rad per unit action]
  double action_clip_ = 0.0;          // robot-side cap; the sim did not clip
  std::array<double, forrest_core::kNumObsJoints> obs_joint_offset_{};  // sim start pose

  // Created in on_configure (their constructors need the parameters)
  std::unique_ptr<forrest_core::Policy> policy_;
  std::unique_ptr<forrest_core::ObservationBuilder> obs_builder_;
  std::unique_ptr<forrest_core::GaitClock> gait_clock_;
  StateMachine state_machine_;

  // Runtime state
  forrest_core::Action last_action_{};
  JointTargets targets_{};
  // action_to_obs_[k] = index in obs_joint_names_ of action joint k
  std::array<std::size_t, forrest_core::kNumActions> action_to_obs_{};

  // TODO: cmd_vel subscription and operator events (non-RT callbacks -> RealtimeThreadSafeBox).
};

}  // namespace forrest_controllers
