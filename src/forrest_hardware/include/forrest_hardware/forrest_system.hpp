#pragma once
// ros2_control hardware component for Forrest. Exposes joint-space interfaces
// (position/velocity state, position command); drives do the PD.
//   read():  bus -> motor SI units -> joint space (hip differential, transmission.hpp)
//   write(): joint position target -> motor position -> bus

#include <string>
#include <vector>

#include "forrest_hardware/transmission.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace forrest_hardware {

class ForrestSystem : public hardware_interface::SystemInterface {
 public:
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;

  hardware_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_error(
      const rclcpp_lifecycle::State& previous_state) override;

  // Real-time: no allocation, locks, unthrottled logging or exceptions.
  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

 private:
  // TODO: members (interface names, motor buffers, DifferentialParams, joint limits, bus)
};

}  // namespace forrest_hardware
