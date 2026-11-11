#include "trajectory_jog.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace cm1_skill {


void TrajectoryJogging::Plan(double position, double limit, double velocity, double time) {
  if (!std::isfinite(position) || !std::isfinite(limit) || !std::isfinite(velocity) ||
      velocity <= 0. || velocity > kMaxVelocity || !std::isfinite(time) || time < 0.)
    throw std::invalid_argument("invalid jogging profile parameters");
  // Planning all the way to the limit preserves the braking distance even
  // when caller timestamps have irregular or large increments.
  profile_.SetMax(velocity, kAcceleration);
  profile_.SetProfile(position, limit);
  start_time_ = time;
  position_ = position;
  velocity_ = 0.;
  stopping_ = false;
  planned_ = true;
}

void TrajectoryJogging::Stop(double position, double velocity, double time) {
  if (!planned_) throw std::logic_error("jogging profile is not planned");
  if (stopping_) return;
  if (!std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(time) || time < 0.)
    throw std::invalid_argument("invalid jogging stop parameters");
  // Like RobotCNC Jogging's release branch, use the last planned velocity,
  // including when release occurs before acceleration has completed.
  stop_position_ = position;
  stop_velocity_ = velocity;
  start_time_ = time;
  stopping_ = true;
}

bool TrajectoryJogging::Run(double time) {
  if (!planned_) throw std::logic_error("jogging profile is not planned");
  if (!std::isfinite(time) || time < 0.) throw std::invalid_argument("invalid jogging sample time");
  const double duration = stopping_ ? std::abs(stop_velocity_) / kAcceleration : profile_.Duration();
  if (!std::isfinite(duration) || duration < 0.) throw std::runtime_error("invalid jog trajectory duration");
  const double elapsed = std::clamp(time - start_time_, 0., duration);
  const bool finished = time - start_time_ >= duration;
  if (stopping_) {
    const double acceleration = std::copysign(kAcceleration, stop_velocity_);
    position_ = stop_position_ + stop_velocity_ * elapsed - 0.5 * acceleration * elapsed * elapsed;
    velocity_ = finished ? 0. : stop_velocity_ - acceleration * elapsed;
  } else {
    position_ = profile_.Pos(elapsed);
    velocity_ = finished ? 0. : profile_.Vel(elapsed);
  }
  return finished;
}

}  // namespace cm1_skill
