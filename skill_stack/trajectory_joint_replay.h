#ifndef CM1_TRAJECTORY_JOINT_REPLAY_H_
#define CM1_TRAJECTORY_JOINT_REPLAY_H_

#include "trajectory_base.h"

namespace cm1_skill {


// Global minimum-jerk quintic interpolation with shared knot v/a and zero
// endpoint v/a. Explicit durations preserve the curve and enforce v/a/jerk bounds.
class TrajectoryJointReplay : public TrajectoryBase {
 public:
  bool Plan(MoveCommand start, MoveCommand goal) override;
  bool Run(double t) override;
  Eigen::Matrix<float, 3, 7> Get() override { return output_; }
  void Reset() override;
  double TimeScale() const { return time_scale_; }
  double SampleTime(std::size_t index) const { return sample_times_.at(index); }
  double MaxVelocity() const { return max_velocity_; }
  double MaxAcceleration() const { return max_acceleration_; }
  double MaxJerk() const { return max_jerk_; }
  Eigen::Matrix<double, 6, 1> MinPositions() const { return min_positions_; }
  Eigen::Matrix<double, 6, 1> MaxPositions() const { return max_positions_; }

 private:
  struct Segment {
    double t, dt;
    Eigen::Matrix<double, 6, 6> c;
  };
  std::vector<Segment> segments_;
  std::vector<double> sample_times_;
  double time_scale_ = 1.;
  double max_velocity_ = 0., max_acceleration_ = 0.;
  double max_jerk_ = 0.;
  Eigen::Matrix<double, 6, 1> min_positions_, max_positions_;
  bool ComputeBounds();
  Eigen::Matrix<float, 3, 7> output_ = Eigen::Matrix<float, 3, 7>::Zero();
};

}  // namespace cm1_skill
#endif
