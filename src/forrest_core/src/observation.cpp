// Builds the 64-float policy observation from RobotState, the command, the previous action
// and the gait clock, in the layout of ObsLayout (= env.py _observations()).

#include "forrest_core/observation.hpp"

namespace forrest_core {

GaitClock::GaitClock(double freq_base_hz, double freq_per_mps)
    : freq_base_hz_(freq_base_hz), freq_per_mps_(freq_per_mps) {}

void GaitClock::reset(double phase) {
  // TODO: wrap into [0, 1)
  phase_ = phase;
}

double GaitClock::frequency(const Command& cmd) const {
  // TODO: env.py _gait_params(): f = base + per_mps * |(vx, vy)|
  (void)cmd;
  return freq_base_hz_;
}

void GaitClock::step(double dt, const Command& cmd) {
  // TODO
  (void)dt;
  (void)cmd;
}

std::array<float, 2> GaitClock::sin_cos() const {
  // TODO
  return {0.0f, 1.0f};
}

namespace {

void put(Observation& obs, std::size_t offset, const auto& value) {
  for (std::size_t i = 0; i < value.size(); ++i)
    obs[offset + i] = static_cast<float>(value[i]);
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
  // TODO: g_body = R(q)^T * (0, 0, -1)
  (void)qw;
  (void)qx;
  (void)qy;
  (void)qz;
  return {0.0, 0.0, -1.0};
}

}  // namespace forrest_core
