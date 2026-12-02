#include <gtest/gtest.h>

#include "forrest_hardware/transmission.hpp"

using namespace forrest_hardware;

// DISABLED_ until transmission.cpp is implemented.
TEST(Transmission, DISABLED_JointToMotorRoundTrip) {
  const DifferentialParams p{};  // ratio 1, signs +1
  const DiffJointPair q{0.3, -0.1};

  const DiffJointPair back = motor_to_joint(joint_to_motor(q, p), p);

  EXPECT_NEAR(back.swing, q.swing, 1e-12);
  EXPECT_NEAR(back.lateral, q.lateral, 1e-12);
}

TEST(Transmission, PureSwingMovesBothMotorsEqually) {
  // TODO: swing = 1, lateral = 0  ->  th1 == th2 (with default params)
  GTEST_SKIP() << "TODO";
}

TEST(Transmission, PowerIsConserved) {
  // TODO: pick random tau_joint and joint velocities, map both to motor side
  //       (velocities via joint_to_motor, torques via joint_torque_to_motor),
  //       check tau_j . qd_j == tau_m . thd_m. Repeat for ratio != 1 and flipped signs.
  GTEST_SKIP() << "TODO";
}
