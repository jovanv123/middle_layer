#include "forrest_hardware/forrest_system.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace forrest_hardware {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

CallbackReturn ForrestSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto& info = get_hardware_info();

  // TODO: validate each joint's interfaces, read hardware params
  (void)info;
  return CallbackReturn::SUCCESS;
}

CallbackReturn ForrestSystem::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  // TODO: open the bus
  return CallbackReturn::SUCCESS;
}

CallbackReturn ForrestSystem::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  // TODO: commands = measured positions, then enable drives
  return CallbackReturn::SUCCESS;
}

CallbackReturn ForrestSystem::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  // TODO: hold / damp, then disable drives
  return CallbackReturn::SUCCESS;
}

CallbackReturn ForrestSystem::on_error(const rclcpp_lifecycle::State& /*previous_state*/) {
  // TODO: make drives safe
  return CallbackReturn::SUCCESS;
}

return_type ForrestSystem::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  // TODO: bus -> SI -> motor_to_joint -> set_state; ERROR on bus timeout / drive fault
  return return_type::OK;
}

return_type ForrestSystem::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  // TODO: get_command (NaN check) -> joint_to_motor -> drive units -> bus
  return return_type::OK;
}

}  // namespace forrest_hardware

// Must match forrest_hardware.xml.
PLUGINLIB_EXPORT_CLASS(forrest_hardware::ForrestSystem, hardware_interface::SystemInterface)
