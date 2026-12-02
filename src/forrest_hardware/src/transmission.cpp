#include "forrest_hardware/transmission.hpp"

namespace forrest_hardware {

DiffJointPair motor_to_joint(const MotorPair& motor, const DifferentialParams& p) {
  // TODO
  (void)motor;
  (void)p;
  return {};
}

MotorPair joint_to_motor(const DiffJointPair& joint, const DifferentialParams& p) {
  // TODO
  (void)joint;
  (void)p;
  return {};
}

MotorPair joint_torque_to_motor(const DiffJointPair& tau_joint, const DifferentialParams& p) {
  // TODO
  (void)tau_joint;
  (void)p;
  return {};
}

}  // namespace forrest_hardware
