#ifndef TRAJECTORY_JOG_H_
#define TRAJECTORY_JOG_H_

#include <kdl/velocityprofile_trap.hpp>

namespace cm1_skill {


// Single-joint jogging profile; all positions/velocities use rad and rad/s.
// Caller owns the control loop, joint selection, feedback and task lifecycle.
class TrajectoryJogging {
 public:
  static constexpr double kMaxVelocity = 0.4;
  static constexpr double kAcceleration = 0.2;

  // Accelerate/cruise toward the directional limit, reserving braking distance.
  // time is the caller's absolute time in seconds, as in subsequent Run calls.
  void Plan(double position, double limit, double velocity, double time);
  // Brake from the latest planned position/velocity. Repeated calls are ignored
  // until Plan starts a new profile; releasing during acceleration is supported.
  void Stop(double position, double velocity, double time);
  // Sample the profile at caller time; true means zero speed at the endpoint.
  bool Run(double time);
  double GetPosition() const { return position_; }
  double GetVelocity() const { return velocity_; }

 private:
  KDL::VelocityProfile_Trap profile_;
  double start_time_ = 0., stop_position_ = 0., stop_velocity_ = 0.;
  double position_ = 0., velocity_ = 0.;
  bool planned_ = false, stopping_ = false;
};


}  // namespace cm1_skill
#endif  // TRAJECTORY_JOG_H_
