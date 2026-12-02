#pragma once
// Observation layout of the trained policy (must match env.py _observations()) and the
// pieces that fill it: RobotState (sensor data), GaitClock, ObservationBuilder.

#include <array>
#include <cstddef>

namespace forrest_core {

inline constexpr std::size_t kNumActions = 8;
inline constexpr std::size_t kNumObsJoints = 20;  // incl. passive joints
inline constexpr std::size_t kObsDim = 64;

struct ObsLayout {
  static constexpr std::size_t lin_vel = 0;       // 3
  static constexpr std::size_t ang_vel = 3;       // 3
  static constexpr std::size_t gravity = 6;       // 3
  static constexpr std::size_t command = 9;       // 3
  static constexpr std::size_t joint_pos = 12;    // kNumObsJoints
  static constexpr std::size_t joint_vel = 32;    // kNumObsJoints
  static constexpr std::size_t prev_action = 52;  // kNumActions
  static constexpr std::size_t clock = 60;        // 2 (sin, cos)
  static constexpr std::size_t contacts = 62;     // 2
};

using Vec3 = std::array<double, 3>;
using Observation = std::array<float, kObsDim>;
using Action = std::array<float, kNumActions>;  // raw network output

struct Command {
  double vx = 0.0;        // [m/s], body frame
  double vy = 0.0;        // [m/s]
  double yaw_rate = 0.0;  // [rad/s]
};

struct RobotState {
  Vec3 lin_vel_body{};
  Vec3 ang_vel_body{};
  Vec3 gravity_body{};                     // unit vector
  std::array<double, kNumObsJoints> q{};   // [rad] raw; build() subtracts the offset
  std::array<double, kNumObsJoints> qd{};  // [rad/s]
  std::array<bool, 2> foot_contact{};      // left, right
};

class GaitClock {
 public:
  GaitClock(double freq_base_hz, double freq_per_mps);

  void reset(double phase = 0.0);

  void step(double dt, const Command& cmd);

  double phase() const { return phase_; }
  double frequency(const Command& cmd) const;  // [Hz]
  std::array<float, 2> sin_cos() const;        // (sin 2*pi*phase, cos 2*pi*phase)

 private:
  double freq_base_hz_;
  double freq_per_mps_;
  double phase_ = 0.0;
};

class ObservationBuilder {
 public:
  explicit ObservationBuilder(const std::array<double, kNumObsJoints>& obs_joint_offset);

  Observation build(const RobotState& state, const Command& cmd, const Action& prev_action,
                    const std::array<float, 2>& clock_sin_cos) const;

 private:
  std::array<double, kNumObsJoints> obs_joint_offset_;
};

Vec3 projected_gravity(double qw, double qx, double qy, double qz);

}  // namespace forrest_core
