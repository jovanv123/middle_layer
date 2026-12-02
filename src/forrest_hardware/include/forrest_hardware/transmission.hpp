#pragma once
// Hip differential: two HEJ 70 motors drive swing + lateral.
//   q_swing = (th1 + th2)/2, q_lateral = (th1 - th2)/2        (velocities likewise)
//   tau_m1 = (tau_s + tau_l)/2, tau_m2 = (tau_s - tau_l)/2
// Ratio and signs are unconfirmed with hardware, hence parameters.

namespace forrest_hardware {

struct DifferentialParams {
  double ratio = 1.0;    // TODO: confirm with mech team
  double sign_m1 = 1.0;  // +1 / -1
  double sign_m2 = 1.0;
};

struct MotorPair {
  double m1 = 0.0;
  double m2 = 0.0;
};

struct DiffJointPair {
  double swing = 0.0;
  double lateral = 0.0;
};

// Also used for velocities (same linear map).
DiffJointPair motor_to_joint(const MotorPair& motor, const DifferentialParams& p);

MotorPair joint_to_motor(const DiffJointPair& joint, const DifferentialParams& p);

// Transpose of the velocity map (power is conserved).
MotorPair joint_torque_to_motor(const DiffJointPair& tau_joint, const DifferentialParams& p);

}  // namespace forrest_hardware
