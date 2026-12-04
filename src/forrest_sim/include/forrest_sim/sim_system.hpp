#pragma once
// ros2_control hardware plugin for the MuJoCo simulation: talks to scripts/sim_bridge.py over topics.

#include <array>
#include <cstddef>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace forrest_sim {

class SimSystem : public hardware_interface::SystemInterface {
 public:
  ~SimSystem() override;

  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;
  hardware_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

 private:
  static constexpr std::size_t kMaxJoints = 64;
  static constexpr std::size_t kSensorValues = 15;

  struct SimState {
    std::array<double, kMaxJoints> q{};
    std::array<double, kMaxJoints> qd{};
    std::array<double, kSensorValues> sensor{};
    bool joints_valid = false;
    bool imu_valid = false;
  };

  void on_joint_states(const sensor_msgs::msg::JointState& msg);
  void on_imu(const sensor_msgs::msg::Imu& msg);
  void on_base_twist(const geometry_msgs::msg::TwistStamped& msg);
  void on_foot_contacts(const std_msgs::msg::Float64MultiArray& msg);

  // From the URDF <ros2_control> block
  std::vector<std::string> joint_names_;
  std::vector<std::string> pos_names_;
  std::vector<std::string> vel_names_;
  std::vector<std::string> cmd_joints_;
  std::vector<std::string> cmd_names_;
  std::vector<std::pair<std::string, std::size_t>> sensor_ifaces_;
  std::string topic_prefix_ = "/forrest_sim";
  double state_timeout_s_ = 120.0;
  bool ground_truth_estimate_ = false;

  // ROS side
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr contacts_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cmd_pub_;

  // Runtime state
  realtime_tools::RealtimeThreadSafeBox<SimState> latest_;
  SimState state_;
  sensor_msgs::msg::JointState cmd_msg_;
};

}  // namespace forrest_sim
