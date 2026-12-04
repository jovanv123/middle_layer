#include "forrest_sim/sim_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>

#include "pluginlib/class_list_macros.hpp"

namespace forrest_sim {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// "orientation.w" -> 3 etc. (layout of SimState::sensor); returns -1 for unknown names.
constexpr int kLinVel = 10;   // linear_velocity.x
constexpr int kContact = 13;  // contact.left
int sensor_index(const std::string& name) {
  static const char* kNames[] = {
      "orientation.x",         "orientation.y",         "orientation.z",
      "orientation.w",         "angular_velocity.x",    "angular_velocity.y",
      "angular_velocity.z",    "linear_acceleration.x", "linear_acceleration.y",
      "linear_acceleration.z", "linear_velocity.x",     "linear_velocity.y",
      "linear_velocity.z",     "contact.left",          "contact.right"};
  for (int i = 0; i < 15; ++i) {
    if (name == kNames[i]) {
      return i;
    }
  }
  return -1;
}

}  // namespace

SimSystem::~SimSystem() {
  if (executor_) {
    executor_->cancel();
  }
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
}

CallbackReturn SimSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto& info = get_hardware_info();
  const auto logger = rclcpp::get_logger("forrest_sim");

  if (auto it = info.hardware_parameters.find("topic_prefix");
      it != info.hardware_parameters.end()) {
    topic_prefix_ = it->second;
  }
  if (auto it = info.hardware_parameters.find("state_timeout_s");
      it != info.hardware_parameters.end()) {
    state_timeout_s_ = std::stod(it->second);
  }
  if (auto it = info.hardware_parameters.find("ground_truth_estimate");
      it != info.hardware_parameters.end()) {
    ground_truth_estimate_ = it->second == "true" || it->second == "1";
  }

  for (const auto& joint : info.joints) {
    if (!joint.state_interfaces.empty()) {
      joint_names_.push_back(joint.name);
      pos_names_.push_back(joint.name + "/position");
      vel_names_.push_back(joint.name + "/velocity");
    }
    for (const auto& cmd : joint.command_interfaces) {
      if (cmd.name != "position") {
        RCLCPP_ERROR(logger, "joint '%s': only position commands are supported, got '%s'",
                     joint.name.c_str(), cmd.name.c_str());
        return CallbackReturn::ERROR;
      }
      cmd_joints_.push_back(joint.name);
      cmd_names_.push_back(joint.name + "/position");
    }
  }
  if (joint_names_.size() > kMaxJoints) {
    RCLCPP_ERROR(logger, "%zu joints, at most %zu supported", joint_names_.size(), kMaxJoints);
    return CallbackReturn::ERROR;
  }

  for (const auto& sensor : info.sensors) {
    for (const auto& iface : sensor.state_interfaces) {
      const int idx = sensor_index(iface.name);
      if (idx < 0) {
        RCLCPP_ERROR(logger, "sensor '%s': unsupported interface '%s'", sensor.name.c_str(),
                     iface.name.c_str());
        return CallbackReturn::ERROR;
      }
      sensor_ifaces_.emplace_back(sensor.name + "/" + iface.name, static_cast<std::size_t>(idx));
    }
  }

  cmd_msg_.name = cmd_joints_;
  cmd_msg_.position.assign(cmd_joints_.size(), 0.0);
  state_.q.fill(kNaN);
  state_.qd.fill(kNaN);
  state_.sensor.fill(kNaN);
  for (std::size_t i = kLinVel; i < kSensorValues; ++i) {
    state_.sensor[i] = 0.0;  // no estimate = 0, as the policy saw it most often without one
  }
  latest_.set([this](SimState& s) { s = state_; });

  RCLCPP_INFO(logger,
              "%zu state joints, %zu commanded joints, %zu sensor interfaces, topics %s/*%s",
              joint_names_.size(), cmd_joints_.size(), sensor_ifaces_.size(), topic_prefix_.c_str(),
              ground_truth_estimate_ ? ", TRUE base velocity + contacts" : "");
  return CallbackReturn::SUCCESS;
}

CallbackReturn SimSystem::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  if (node_) {
    return CallbackReturn::SUCCESS;
  }
  node_ = rclcpp::Node::make_shared("forrest_sim_hardware");
  const auto qos = rclcpp::SensorDataQoS();
  joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      topic_prefix_ + "/joint_states", qos,
      [this](const sensor_msgs::msg::JointState& msg) { on_joint_states(msg); });
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
      topic_prefix_ + "/imu", qos, [this](const sensor_msgs::msg::Imu& msg) { on_imu(msg); });
  if (ground_truth_estimate_) {
    twist_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
        topic_prefix_ + "/ground_truth/base_twist", 10,
        [this](const geometry_msgs::msg::TwistStamped& msg) { on_base_twist(msg); });
    contacts_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        topic_prefix_ + "/ground_truth/foot_contacts", 10,
        [this](const std_msgs::msg::Float64MultiArray& msg) { on_foot_contacts(msg); });
  }
  cmd_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      topic_prefix_ + "/joint_commands", rclcpp::SensorDataQoS());

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_thread_ = std::thread([this] { executor_->spin(); });
  return CallbackReturn::SUCCESS;
}

CallbackReturn SimSystem::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  const auto logger = rclcpp::get_logger("forrest_sim");
  const auto start = std::chrono::steady_clock::now();
  auto last_log = start;
  while (rclcpp::ok()) {
    bool ready = false;
    latest_.set(
        [&](SimState& s) { ready = s.joints_valid && (sensor_ifaces_.empty() || s.imu_valid); });
    if (ready) {
      RCLCPP_INFO(logger, "receiving simulator data");
      return CallbackReturn::SUCCESS;
    }
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - start).count() > state_timeout_s_) {
      RCLCPP_ERROR(logger,
                   "no data on %s/joint_states and %s/imu after %.0f s: is sim_bridge.py running?",
                   topic_prefix_.c_str(), topic_prefix_.c_str(), state_timeout_s_);
      return CallbackReturn::ERROR;
    }
    if (std::chrono::duration<double>(now - last_log).count() > 5.0) {
      RCLCPP_INFO(logger, "waiting for the simulator on %s/* ...", topic_prefix_.c_str());
      last_log = now;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return CallbackReturn::ERROR;
}

void SimSystem::on_joint_states(const sensor_msgs::msg::JointState& msg) {
  latest_.set([&](SimState& s) {
    for (std::size_t j = 0; j < joint_names_.size(); ++j) {
      s.q[j] = kNaN;
      s.qd[j] = kNaN;
      for (std::size_t k = 0; k < msg.name.size(); ++k) {
        if (msg.name[k] == joint_names_[j]) {
          s.q[j] = k < msg.position.size() ? msg.position[k] : kNaN;
          s.qd[j] = k < msg.velocity.size() ? msg.velocity[k] : kNaN;
          break;
        }
      }
    }
    s.joints_valid = true;
  });
}

void SimSystem::on_imu(const sensor_msgs::msg::Imu& msg) {
  latest_.set([&](SimState& s) {
    const double v[] = {msg.orientation.x,         msg.orientation.y,
                        msg.orientation.z,         msg.orientation.w,
                        msg.angular_velocity.x,    msg.angular_velocity.y,
                        msg.angular_velocity.z,    msg.linear_acceleration.x,
                        msg.linear_acceleration.y, msg.linear_acceleration.z};
    std::copy(std::begin(v), std::end(v), s.sensor.begin());
    s.imu_valid = true;
  });
}

void SimSystem::on_base_twist(const geometry_msgs::msg::TwistStamped& msg) {
  latest_.set([&](SimState& s) {
    s.sensor[kLinVel + 0] = msg.twist.linear.x;
    s.sensor[kLinVel + 1] = msg.twist.linear.y;
    s.sensor[kLinVel + 2] = msg.twist.linear.z;
  });
}

void SimSystem::on_foot_contacts(const std_msgs::msg::Float64MultiArray& msg) {
  if (msg.data.size() != 2) {
    return;
  }
  latest_.set([&](SimState& s) {
    s.sensor[kContact + 0] = msg.data[0];
    s.sensor[kContact + 1] = msg.data[1];
  });
}

return_type SimSystem::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  // Non-blocking: if a subscription holds the lock right now, keep last cycle's values.
  (void)latest_.try_get([this](const SimState& s) { state_ = s; });
  for (std::size_t j = 0; j < joint_names_.size(); ++j) {
    set_state(pos_names_[j], state_.q[j]);
    set_state(vel_names_[j], state_.qd[j]);
  }
  for (const auto& [name, idx] : sensor_ifaces_) {
    set_state(name, state_.sensor[idx]);
  }
  return return_type::OK;
}

return_type SimSystem::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  for (std::size_t i = 0; i < cmd_names_.size(); ++i) {
    const double v = get_command<double>(cmd_names_[i]);
    if (!std::isfinite(v)) {
      return return_type::OK;  // never send NaN targets; the simulator keeps the previous ones
    }
    cmd_msg_.position[i] = v;
  }
  cmd_msg_.header.stamp = node_->now();
  cmd_pub_->publish(cmd_msg_);
  return return_type::OK;
}

}  // namespace forrest_sim

PLUGINLIB_EXPORT_CLASS(forrest_sim::SimSystem, hardware_interface::SystemInterface)
