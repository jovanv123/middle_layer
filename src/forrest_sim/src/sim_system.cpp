// ---- SimSystem ------------------------------------------------------------------------------
// Hardware plugin for the MuJoCo sim. sim_bridge.py runs the physics; this talks to it over topics.
// on_init        reads the URDF <ros2_control> block: which joints have state / command
//                interfaces, which sensor interfaces exist, and the params topic_prefix,
//                state_timeout_s and ground_truth_estimate.
// on_configure   creates its own node + executor thread with the subscriptions and the publisher.
// on_activate    waits until the sim has sent joint and IMU data (no NaN states at the start).
// callbacks      (spin thread) lock mutex_ and write the newest data into latest_.
// read           tries to lock mutex_ (never waits) and copies latest_ into state_, then
//                state_ into the state interfaces. If the lock is busy, last cycle's state_ is used.
// write          publishes the position commands on <prefix>/joint_commands.
//
// SimState::sensor layout:
//   0-3   orientation x, y, z, w          4-6    angular_velocity x, y, z
//   7-9   linear_acceleration x, y, z     10-12  linear_velocity x, y, z
//   13-14 contact left, right
// linear_velocity and contact come from <prefix>/base_twist and <prefix>/foot_contacts only if
// ground_truth_estimate is true; otherwise they stay 0.
// ---------------------------------------------------------------------------------------------

#include "forrest_sim/sim_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "pluginlib/class_list_macros.hpp"

namespace forrest_sim {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

const std::array<std::string, 15> kSensorNames = {
    "orientation.x",         "orientation.y",         "orientation.z",      "orientation.w",
    "angular_velocity.x",    "angular_velocity.y",    "angular_velocity.z", "linear_acceleration.x",
    "linear_acceleration.y", "linear_acceleration.z", "linear_velocity.x",  "linear_velocity.y",
    "linear_velocity.z",     "contact.left",          "contact.right"};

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
  const auto log = rclcpp::get_logger("forrest_sim");
  const auto& hw_params = info.hardware_parameters;

  // Read hardware parameters
  if (hw_params.count("topic_prefix")) {
    topic_prefix_ = hw_params.at("topic_prefix");
  }
  if (hw_params.count("state_timeout_s")) {
    state_timeout_s_ = std::stod(hw_params.at("state_timeout_s"));
  }
  if (hw_params.count("ground_truth_estimate")) {
    const auto& v = hw_params.at("ground_truth_estimate");
    ground_truth_estimate_ = v == "true" || v == "1";
  }

  // Validate and store joint interfaces
  for (const auto& joint : info.joints) {
    if (!joint.state_interfaces.empty()) {
      joint_names_.push_back(joint.name);
      pos_names_.push_back(joint.name + "/position");
      vel_names_.push_back(joint.name + "/velocity");
    }
    for (const auto& cmd : joint.command_interfaces) {
      if (cmd.name != "position") {
        RCLCPP_ERROR(log, "joint '%s': only position commands are supported, got '%s'",
                     joint.name.c_str(), cmd.name.c_str());
        return CallbackReturn::ERROR;
      }
      cmd_joints_.push_back(joint.name);
      cmd_names_.push_back(joint.name + "/position");
    }
  }
  if (joint_names_.size() > kMaxJoints) {
    RCLCPP_ERROR(log, "%zu joints, at most %zu supported", joint_names_.size(), kMaxJoints);
    return CallbackReturn::ERROR;
  }

  // Validate and store sensor interfaces
  for (const auto& sensor : info.sensors) {
    for (const auto& iface : sensor.state_interfaces) {
      const auto it = std::find(kSensorNames.begin(), kSensorNames.end(), iface.name);
      if (it == kSensorNames.end()) {
        RCLCPP_ERROR(log, "sensor '%s': unsupported interface '%s'", sensor.name.c_str(),
                     iface.name.c_str());
        return CallbackReturn::ERROR;
      }
      const auto index = static_cast<std::size_t>(it - kSensorNames.begin());
      sensor_ifaces_.emplace_back(sensor.name + "/" + iface.name, index);
    }
  }

  // Initialize command message with joint names and zero positions
  cmd_msg_.name = cmd_joints_;
  cmd_msg_.position.assign(cmd_joints_.size(), 0.0);

  // Initialize state with NaNs for joints and sensors
  state_.q.fill(kNaN);
  state_.qd.fill(kNaN);
  state_.sensor.fill(kNaN);
  for (std::size_t i = 10; i < kSensorValues; ++i) {
    state_.sensor[i] = 0.0;
  }
  latest_ = state_;

  RCLCPP_INFO(log, "%zu state joints, %zu commanded joints, %zu sensor interfaces, topics %s/*%s",
              joint_names_.size(), cmd_joints_.size(), sensor_ifaces_.size(), topic_prefix_.c_str(),
              ground_truth_estimate_ ? ", TRUE base velocity + contacts" : "");
  return CallbackReturn::SUCCESS;
}

CallbackReturn SimSystem::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  if (node_) {
    return CallbackReturn::SUCCESS;
  }
  node_ = rclcpp::Node::make_shared("forrest_sim_hardware");

  joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      topic_prefix_ + "/joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState& msg) { on_joint_states(msg); });
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
      topic_prefix_ + "/imu", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu& msg) { on_imu(msg); });

  if (ground_truth_estimate_) {
    twist_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
        topic_prefix_ + "/base_twist", 10,
        [this](const geometry_msgs::msg::TwistStamped& msg) { on_base_twist(msg); });
    contacts_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        topic_prefix_ + "/foot_contacts", 10,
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
  const auto log = rclcpp::get_logger("forrest_sim");
  const auto start = std::chrono::steady_clock::now();
  auto last_log = start;

  while (rclcpp::ok()) {
    bool ready = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ready = latest_.joints_valid && (sensor_ifaces_.empty() || latest_.imu_valid);
    }
    if (ready) {
      RCLCPP_INFO(log, "receiving simulator data");
      return CallbackReturn::SUCCESS;
    }

    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - start).count() > state_timeout_s_) {
      RCLCPP_ERROR(log,
                   "no data on %s/joint_states and %s/imu after %.0f s: is sim_bridge.py running?",
                   topic_prefix_.c_str(), topic_prefix_.c_str(), state_timeout_s_);
      return CallbackReturn::ERROR;
    }
    if (std::chrono::duration<double>(now - last_log).count() > 5.0) {
      RCLCPP_INFO(log, "waiting for the simulator on %s/* ...", topic_prefix_.c_str());
      last_log = now;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return CallbackReturn::ERROR;
}

void SimSystem::on_joint_states(const sensor_msgs::msg::JointState& msg) {
  std::lock_guard<std::mutex> lock(mutex_);

  for (std::size_t j = 0; j < joint_names_.size(); ++j) {
    latest_.q[j] = kNaN;
    latest_.qd[j] = kNaN;

    const auto it = std::find(msg.name.begin(), msg.name.end(), joint_names_[j]);
    if (it == msg.name.end()) {
      continue;
    }
    const auto k = static_cast<std::size_t>(it - msg.name.begin());
    if (k < msg.position.size()) {
      latest_.q[j] = msg.position[k];
    }
    if (k < msg.velocity.size()) {
      latest_.qd[j] = msg.velocity[k];
    }
  }
  latest_.joints_valid = true;
}

void SimSystem::on_imu(const sensor_msgs::msg::Imu& msg) {
  std::lock_guard<std::mutex> lock(mutex_);

  latest_.sensor[0] = msg.orientation.x;
  latest_.sensor[1] = msg.orientation.y;
  latest_.sensor[2] = msg.orientation.z;
  latest_.sensor[3] = msg.orientation.w;
  latest_.sensor[4] = msg.angular_velocity.x;
  latest_.sensor[5] = msg.angular_velocity.y;
  latest_.sensor[6] = msg.angular_velocity.z;
  latest_.sensor[7] = msg.linear_acceleration.x;
  latest_.sensor[8] = msg.linear_acceleration.y;
  latest_.sensor[9] = msg.linear_acceleration.z;
  latest_.imu_valid = true;
}

void SimSystem::on_base_twist(const geometry_msgs::msg::TwistStamped& msg) {
  std::lock_guard<std::mutex> lock(mutex_);

  latest_.sensor[10] = msg.twist.linear.x;
  latest_.sensor[11] = msg.twist.linear.y;
  latest_.sensor[12] = msg.twist.linear.z;
}

void SimSystem::on_foot_contacts(const std_msgs::msg::Float64MultiArray& msg) {
  if (msg.data.size() != 2) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);

  latest_.sensor[13] = msg.data[0];
  latest_.sensor[14] = msg.data[1];
}

return_type SimSystem::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  // Real-time loop: never wait for the lock. If a callback holds it, keep last cycle's state_.
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (lock.owns_lock()) {
    state_ = latest_;
  }
  lock.unlock();

  for (std::size_t j = 0; j < joint_names_.size(); ++j) {
    set_state(pos_names_[j], state_.q[j]);
    set_state(vel_names_[j], state_.qd[j]);
  }
  for (const auto& [name, index] : sensor_ifaces_) {
    set_state(name, state_.sensor[index]);
  }

  return return_type::OK;
}

return_type SimSystem::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  for (std::size_t i = 0; i < cmd_names_.size(); ++i) {
    const double v = get_command<double>(cmd_names_[i]);
    if (!std::isfinite(v)) {
      return return_type::OK;
    }
    cmd_msg_.position[i] = v;
  }

  cmd_msg_.header.stamp = node_->now();
  cmd_pub_->publish(cmd_msg_);
  return return_type::OK;
}

}  // namespace forrest_sim

PLUGINLIB_EXPORT_CLASS(forrest_sim::SimSystem, hardware_interface::SystemInterface)
