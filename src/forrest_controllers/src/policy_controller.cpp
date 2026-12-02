// ---- PolicyController ----------------------------------------------------------------------
// on_init        declares the parameters; their values come from controllers.yaml.
// on_configure   validates them and stores them in members (joint_names_, obs_joint_names_, ...),
//                builds action_to_obs_ and creates the policy, observation builder and gait clock.
// state_interface_configuration() / command_interface_configuration()
//                return the LISTS of interface names (must match the URDF <ros2_control> block).
//                At activation the controller manager looks them up and fills state_interfaces_ /
//                command_interfaces_ with handles.
// on_activate    checks the interface counts, holds the current position, resets the memory.
// update         every cycle: read state -> observation -> policy -> targets -> write.
// ---------------------------------------------------------------------------------------------

#include "forrest_controllers/policy_controller.hpp"

#include <algorithm>
#include <cmath>
#include <set>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace forrest_controllers {

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

namespace {

// "package://<pkg>/<rel>" -> <share dir of pkg>/<rel>; anything else is returned unchanged.
// Throws if the package is not found.
std::string resolve_package_path(const std::string& path) {
  const std::string prefix = "package://";
  if (path.rfind(prefix, 0) != 0) {
    return path;
  }
  const auto rest = path.substr(prefix.size());
  const auto slash = rest.find('/');
  const auto pkg = rest.substr(0, slash);
  const auto rel = slash == std::string::npos ? std::string{} : rest.substr(slash);
  return ament_index_cpp::get_package_share_directory(pkg) + rel;
}

}  // namespace

InterfaceConfiguration PolicyController::command_interface_configuration() const {
  InterfaceConfiguration cfg;
  cfg.type = interface_configuration_type::INDIVIDUAL;

  for (const auto& joint : joint_names_) {
    cfg.names.push_back(joint + "/position");
  }
  return cfg;
}

InterfaceConfiguration PolicyController::state_interface_configuration() const {
  InterfaceConfiguration cfg;
  cfg.type = interface_configuration_type::INDIVIDUAL;

  for (const auto& joint : obs_joint_names_) {
    cfg.names.push_back(joint + "/position");
    cfg.names.push_back(joint + "/velocity");
  }

  cfg.names.push_back("imu/orientation.x");
  cfg.names.push_back("imu/orientation.y");
  cfg.names.push_back("imu/orientation.z");
  cfg.names.push_back("imu/orientation.w");
  cfg.names.push_back("imu/angular_velocity.x");
  cfg.names.push_back("imu/angular_velocity.y");
  cfg.names.push_back("imu/angular_velocity.z");

  return cfg;
}

CallbackReturn PolicyController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::vector<std::string>>("obs_joints", {});
    auto_declare<std::string>("model_path", "");
    auto_declare<std::vector<double>>("default_pos", {});
    auto_declare<std::vector<double>>("action_scale", {});
    auto_declare<std::vector<double>>("obs_joint_offset", {});
    auto_declare<double>("action_clip", 0.0);
    auto_declare<double>("gait_freq_base_hz", 0.0);
    auto_declare<double>("gait_freq_per_mps", 0.0);

  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init failed: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyController::on_configure(const rclcpp_lifecycle::State&) {
  using forrest_core::kNumActions;
  using forrest_core::kNumObsJoints;
  const auto& log = get_node()->get_logger();
  auto param = [this](const char* name) { return get_node()->get_parameter(name); };

  try {
    joint_names_ = param("joints").as_string_array();
    if (joint_names_.size() != kNumActions) {
      RCLCPP_ERROR(log, "'joints' has %zu entries, expected %zu", joint_names_.size(), kNumActions);
      return CallbackReturn::ERROR;
    }

    obs_joint_names_ = param("obs_joints").as_string_array();
    if (obs_joint_names_.size() != kNumObsJoints) {
      RCLCPP_ERROR(log, "'obs_joints' has %zu entries, expected %zu", obs_joint_names_.size(),
                   kNumObsJoints);
      return CallbackReturn::ERROR;
    }

    if (std::set<std::string>(joint_names_.begin(), joint_names_.end()).size() !=
            joint_names_.size() ||
        std::set<std::string>(obs_joint_names_.begin(), obs_joint_names_.end()).size() !=
            obs_joint_names_.size()) {
      RCLCPP_ERROR(log, "'joints' or 'obs_joints' contains a duplicate name");
      return CallbackReturn::ERROR;
    }

    for (std::size_t k = 0; k < kNumActions; ++k) {
      const auto it = std::find(obs_joint_names_.begin(), obs_joint_names_.end(), joint_names_[k]);
      if (it == obs_joint_names_.end()) {
        RCLCPP_ERROR(log, "action joint '%s' is not in 'obs_joints'", joint_names_[k].c_str());
        return CallbackReturn::ERROR;
      }
      action_to_obs_[k] = static_cast<std::size_t>(it - obs_joint_names_.begin());
    }

    model_path_ = param("model_path").as_string();
    if (model_path_.empty()) {
      RCLCPP_ERROR(log, "'model_path' is empty");
      return CallbackReturn::ERROR;
    }
    model_path_ = resolve_package_path(model_path_);

    default_pos_ = param("default_pos").as_double_array();
    action_scale_ = param("action_scale").as_double_array();
    if (default_pos_.size() != kNumActions || action_scale_.size() != kNumActions) {
      RCLCPP_ERROR(log, "'default_pos' (%zu) and 'action_scale' (%zu) need %zu entries each",
                   default_pos_.size(), action_scale_.size(), kNumActions);
      return CallbackReturn::ERROR;
    }
    if (std::any_of(action_scale_.begin(), action_scale_.end(),
                    [](double s) { return !(s > 0.0); })) {
      RCLCPP_ERROR(log, "every 'action_scale' entry must be > 0");
      return CallbackReturn::ERROR;
    }

    const auto offset = param("obs_joint_offset").as_double_array();
    if (offset.size() != kNumObsJoints) {
      RCLCPP_ERROR(log, "'obs_joint_offset' has %zu entries, expected %zu", offset.size(),
                   kNumObsJoints);
      return CallbackReturn::ERROR;
    }
    std::copy(offset.begin(), offset.end(), obs_joint_offset_.begin());

    action_clip_ = param("action_clip").as_double();
    if (!(action_clip_ > 0.0)) {
      RCLCPP_ERROR(log, "'action_clip' must be > 0");
      return CallbackReturn::ERROR;
    }

    const double freq_base = param("gait_freq_base_hz").as_double();
    const double freq_per_mps = param("gait_freq_per_mps").as_double();
    if (!(freq_base > 0.0)) {
      RCLCPP_ERROR(log, "'gait_freq_base_hz' must be > 0");
      return CallbackReturn::ERROR;
    }

    policy_ = std::make_unique<forrest_core::Policy>(model_path_);
    obs_builder_ = std::make_unique<forrest_core::ObservationBuilder>(obs_joint_offset_);
    gait_clock_ = std::make_unique<forrest_core::GaitClock>(freq_base, freq_per_mps);

  } catch (const std::exception& e) {
    RCLCPP_ERROR(log, "on_configure failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(log, "configured: %zu action joints, %zu obs joints, policy %s", joint_names_.size(),
              obs_joint_names_.size(), model_path_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyController::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  const std::size_t n_states = 2 * forrest_core::kNumObsJoints + 7;
  if (state_interfaces_.size() != n_states ||
      command_interfaces_.size() != forrest_core::kNumActions) {
    RCLCPP_ERROR(
        get_node()->get_logger(),
        "Wrong interface count: expected %zu state and %zu command interfaces, got %zu and %zu",
        n_states, forrest_core::kNumActions, state_interfaces_.size(), command_interfaces_.size());
    return CallbackReturn::ERROR;
  }

  hold_position(read_robot_state());

  last_action_.fill(0.0f);
  gait_clock_->reset(0.0);

  state_machine_ = StateMachine{};

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyController::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  hold_position(read_robot_state());
  return CallbackReturn::SUCCESS;
}

return_type PolicyController::update(const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  const auto state = read_robot_state();

  switch (state_machine_.mode()) {
    case Mode::Policy:
      if (!run_policy_step(state, period.seconds())) {
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                              "policy output not finite: keeping last targets, going to Fault");
        state_machine_.handle(Event::LimitViolation);
      }
      write_targets();
      break;

    // TODO: Homing / Stand ramp to a pose; Fault / Damp latch position on entry.
    case Mode::Init:
    case Mode::Homing:
    case Mode::Stand:
    case Mode::Fault:
    case Mode::Damp:
      write_targets();
      break;
  }

  return return_type::OK;
}

forrest_core::RobotState PolicyController::read_robot_state() const {
  forrest_core::RobotState s{};

  s.ang_vel_body = {state_interfaces_[44].get_optional().value_or(NAN),
                    state_interfaces_[45].get_optional().value_or(NAN),
                    state_interfaces_[46].get_optional().value_or(NAN)};

  s.gravity_body =
      forrest_core::projected_gravity(state_interfaces_[43].get_optional().value_or(NAN),
                                      state_interfaces_[40].get_optional().value_or(NAN),
                                      state_interfaces_[41].get_optional().value_or(NAN),
                                      state_interfaces_[42].get_optional().value_or(NAN));

  for (size_t i = 0; i < forrest_core::kNumObsJoints; ++i) {
    s.q[i] = state_interfaces_[2 * i].get_optional().value_or(NAN);
    s.qd[i] = state_interfaces_[2 * i + 1].get_optional().value_or(NAN);
  }

  s.foot_contact = {false, false};

  return s;
}

bool PolicyController::run_policy_step(const forrest_core::RobotState& state, double dt) {
  const auto cmd = forrest_core::Command{};  // TODO: from cmd_vel; zero = stand still

  gait_clock_->step(dt, cmd);

  const auto obs = obs_builder_->build(state, cmd, last_action_, gait_clock_->sin_cos());
  const auto action = policy_->infer(obs);

  // NaN/Inf must never reach the drives.
  for (float a : action) {
    if (!std::isfinite(a)) {
      return false;
    }
  }

  last_action_ = action;  // raw (unclipped), fed back as prev_action
  for (std::size_t k = 0; k < forrest_core::kNumActions; ++k) {
    const double a = std::clamp(static_cast<double>(last_action_[k]), -action_clip_, action_clip_);
    targets_[k] = default_pos_[k] + action_scale_[k] * a;
  }
  return true;
}

void PolicyController::write_targets() {
  for (std::size_t k = 0; k < forrest_core::kNumActions; ++k) {
    if (!command_interfaces_[k].set_value(targets_[k])) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "could not write command for '%s'", joint_names_[k].c_str());
    }
  }
}

void PolicyController::hold_position(const forrest_core::RobotState& state) {
  for (std::size_t k = 0; k < forrest_core::kNumActions; ++k) {
    targets_[k] = state.q[action_to_obs_[k]];
  }
  write_targets();
}

}  // namespace forrest_controllers

PLUGINLIB_EXPORT_CLASS(forrest_controllers::PolicyController,
                       controller_interface::ControllerInterface)
