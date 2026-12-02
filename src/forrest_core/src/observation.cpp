// Builds the 64-float policy observation from RobotState, the command, the previous action
// and the gait clock, in the layout of ObsLayout (= env.py _observations()).

#include "forrest_core/observation.hpp"

#include <cmath>

namespace forrest_core {

GaitClock::GaitClock(double freq_base_hz, double freq_per_mps)
    : freq_base_hz_(freq_base_hz), freq_per_mps_(freq_per_mps) {}

void GaitClock::reset(double phase) {
  phase_ = std::fmod(phase, 1.0);
  if (phase_ < 0.0)
    phase_ += 1.0;
}

double GaitClock::frequency(const Command& cmd) const {
  const double speed = std::hypot(cmd.vx, cmd.vy);

  return freq_base_hz_ + freq_per_mps_ * speed;
}

void GaitClock::step(double dt, const Command& cmd) {
  phase_ += dt * frequency(cmd);
  phase_ = std::fmod(phase_, 1.0);
}

std::array<float, 2> GaitClock::sin_cos() const {
  const double a = 2.0 * M_PI * phase_;
  return {static_cast<float>(std::sin(a)), static_cast<float>(std::cos(a))};
}

namespace {

void put(Observation& obs, std::size_t offset, const auto& value) {
  for (std::size_t i = 0; i < value.size(); ++i)
    obs[offset + i] = static_cast<float>(value[i]);
}

Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

}  // namespace

ObservationBuilder::ObservationBuilder(const std::array<double, kNumObsJoints>& obs_joint_offset)
    : obs_joint_offset_(obs_joint_offset) {}

Observation ObservationBuilder::build(const RobotState& state, const Command& cmd,
                                      const Action& prev_action,
                                      const std::array<float, 2>& clock_sin_cos) const {
  Observation obs{};

  put(obs, ObsLayout::lin_vel, state.lin_vel_body);
  put(obs, ObsLayout::ang_vel, state.ang_vel_body);

  put(obs, ObsLayout::gravity, state.gravity_body);
  put(obs, ObsLayout::command, std::array<double, 3>{cmd.vx, cmd.vy, cmd.yaw_rate});

  // The sim observes q - q0 (start pose).
  std::array<double, kNumObsJoints> q_rel{};
  for (std::size_t i = 0; i < kNumObsJoints; ++i)
    q_rel[i] = state.q[i] - obs_joint_offset_[i];

  put(obs, ObsLayout::joint_pos, q_rel);
  put(obs, ObsLayout::joint_vel, state.qd);
  put(obs, ObsLayout::prev_action, prev_action);
  put(obs, ObsLayout::clock, clock_sin_cos);
  put(obs, ObsLayout::contacts,
      std::array<double, 2>{state.foot_contact[0] ? 1.0f : 0.0f,
                            state.foot_contact[1] ? 1.0f : 0.0f});

  return obs;
}

Vec3 projected_gravity(double qw, double qx, double qy, double qz) {

  // Function that calculates the robots tilt relative to gravity in the body frame. 
  // (basically just normal roll and pitch)
  const Vec3 v{0.0, 0.0, -1.0};
  const Vec3 u{qx, qy, qz};
  const Vec3 c = cross(u, v);
  const Vec3 t{2.0 * c[0], 2.0 * c[1], 2.0 * c[2]};
  const Vec3 ut = cross(u, t);
  return {v[0] - qw * t[0] + ut[0], v[1] - qw * t[1] + ut[1], v[2] - qw * t[2] + ut[2]};
}

}  // namespace forrest_core
