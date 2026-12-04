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

// "Start" -> Event::Start (names as in StateMachine::to_string). Relies on Reset being the last Event.
std::optional<Event> parse_event(const std::string& name) {
  for (int i = 0; i <= static_cast<int>(Event::Reset); ++i) {
    const auto e = static_cast<Event>(i);
    if (StateMachine::to_string(e) == name) {
      return e;
    }
  }
  return std::nullopt;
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

  for (const char* name : {"orientation.x", "orientation.y", "orientation.z", "orientation.w",
                           "angular_velocity.x", "angular_velocity.y", "angular_velocity.z"}) {
    cfg.names.push_back(imu_sensor_ + "/" + name);
  }
  for (const char* name : {"linear_velocity.x", "linear_velocity.y", "linear_velocity.z",
                           "contact.left", "contact.right"}) {
    cfg.names.push_back(base_state_sensor_ + "/" + name);
  }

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
    auto_declare<std::string>("imu_sensor", "imu");
    auto_declare<std::string>("base_state_sensor", "base_state");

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

    imu_sensor_ = param("imu_sensor").as_string();
    base_state_sensor_ = param("base_state_sensor").as_string();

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

    event_sub_ = get_node()->create_subscription<std_msgs::msg::String>(
        "~/event", 10, [this](const std_msgs::msg::String& msg) {
          const auto e = parse_event(msg.data);
          if (!e) {
            RCLCPP_WARN(get_node()->get_logger(), "unknown event '%s'", msg.data.c_str());
          } else if (!event_queue_.push(*e)) {
            RCLCPP_WARN(get_node()->get_logger(), "event queue full, dropped '%s'",
                        msg.data.c_str());
          }
        });
    cmd_sub_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
        "~/cmd_vel", 10, [this](const geometry_msgs::msg::Twist& msg) {
          cmd_box_.set(
              [&](forrest_core::Command& c) { c = {msg.linear.x, msg.linear.y, msg.angular.z}; });
        });

    obs_msg_.data.assign(forrest_core::kObsDim, 0.0f);
    obs_pub_ =
        std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Float32MultiArray>>(
            get_node()->create_publisher<std_msgs::msg::Float32MultiArray>(
                "~/debug/observation", rclcpp::SensorDataQoS()));

  } catch (const std::exception& e) {
    RCLCPP_ERROR(log, "on_configure failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(log, "configured: %zu action joints, %zu obs joints, policy %s", joint_names_.size(),
              obs_joint_names_.size(), model_path_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyController::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  const std::size_t n_states = 2 * forrest_core::kNumObsJoints + 7 + 5;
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
  prev_mode_ = state_machine_.mode();
  Event stale;
  while (event_queue_.pop(stale)) {
  }  // events sent while inactive don't count
  cmd_ = {};

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyController::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  hold_position(read_robot_state());
  return CallbackReturn::SUCCESS;
}

return_type PolicyController::update(const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  const auto state = read_robot_state();
  const auto& log = get_node()->get_logger();

  // Operator input, handed over by the subscription callbacks.
  Event e;
  while (event_queue_.pop(e)) {
    if (!state_machine_.handle(e)) {
      RCLCPP_INFO(log, "event %s ignored in mode %s", StateMachine::to_string(e).data(),
                  StateMachine::to_string(state_machine_.mode()).data());
    }
  }
  if (const auto c = cmd_box_.try_get()) {
    cmd_ = *c;
  }

  if (state_machine_.mode() != prev_mode_) {
    RCLCPP_INFO(log, "mode %s -> %s", StateMachine::to_string(prev_mode_).data(),
                StateMachine::to_string(state_machine_.mode()).data());
    on_mode_entered(state_machine_.mode(), state);
    prev_mode_ = state_machine_.mode();
  }

  switch (state_machine_.mode()) {
    case Mode::Policy:
      if (!run_policy_step(state, period.seconds())) {
        RCLCPP_ERROR_THROTTLE(log, *get_node()->get_clock(), 1000,
                              "policy output not finite: keeping last targets, going to Fault");
        state_machine_.handle(Event::LimitViolation);
      }
      write_targets();
      break;

    // TODO: Homing / Stand ramp to a pose. Until then they keep the targets latched on entry.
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

  s.lin_vel_body = {state_interfaces_[47].get_optional().value_or(NAN),
                    state_interfaces_[48].get_optional().value_or(NAN),
                    state_interfaces_[49].get_optional().value_or(NAN)};

  s.foot_contact = {state_interfaces_[50].get_optional().value_or(0.0) > 0.5,
                    state_interfaces_[51].get_optional().value_or(0.0) > 0.5};

  return s;
}

bool PolicyController::run_policy_step(const forrest_core::RobotState& state, double dt) {
  const auto& cmd = cmd_;

  gait_clock_->step(dt, cmd);

  const auto obs = obs_builder_->build(state, cmd, last_action_, gait_clock_->sin_cos());
  const auto action = policy_->infer(obs);

  std::copy(obs.begin(), obs.end(), obs_msg_.data.begin());
  (void)obs_pub_->try_publish(obs_msg_);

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
    const double q = state.q[action_to_obs_[k]];
    if (std::isfinite(q)) {
      targets_[k] = q;  // a failed reading keeps that joint's previous target
    }
  }
  write_targets();
}

void PolicyController::on_mode_entered(Mode mode, const forrest_core::RobotState& state) {
  switch (mode) {
    case Mode::Policy:
      last_action_.fill(0.0f);  // fresh start, like a training episode
      gait_clock_->reset(0.0);
      break;
    case Mode::Init:
    case Mode::Homing:
    case Mode::Stand:
    case Mode::Fault:
    case Mode::Damp:
      hold_position(state);  // latch where the robot is now
      break;
  }
}

}  // namespace forrest_controllers

PLUGINLIB_EXPORT_CLASS(forrest_controllers::PolicyController,
                       controller_interface::ControllerInterface)
