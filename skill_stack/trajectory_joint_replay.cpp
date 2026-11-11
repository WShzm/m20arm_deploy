#include "trajectory_joint_replay.h"
#include <Eigen/SparseCholesky>
#include <unsupported/Eigen/Polynomials>

namespace cm1_skill {


namespace {
using Coefficients = Eigen::Matrix<double, 6, 1>;

double Evaluate(const Coefficients& c, double u, int derivative = 0) {
  double value = 0.;
  for (int i = 5; i >= derivative; --i) {
    double factor = 1.;
    for (int k = 0; k < derivative; ++k) factor *= i - k;
    value = value * u + factor * c(i);
  }
  return value;
}

std::vector<double> CriticalPoints(const Coefficients& c, int derivative) {
  Eigen::VectorXd polynomial(6 - derivative);
  for (int i = derivative; i < 6; ++i) {
    double factor = 1.;
    for (int k = 0; k < derivative; ++k) factor *= i - k;
    polynomial(i - derivative) = c(i) * factor;
  }
  const double tolerance = polynomial.cwiseAbs().maxCoeff() * 1e-12;
  while (polynomial.size() > 1 && std::abs(polynomial(polynomial.size() - 1)) <= tolerance) polynomial.conservativeResize(polynomial.size() - 1);
  std::vector<double> points{0., 1.};
  if (polynomial.size() == 2) {
    const double root = -polynomial(0) / polynomial(1);
    if (root > 0. && root < 1.) points.push_back(root);
  } else if (polynomial.size() > 2) {
    Eigen::PolynomialSolver<double, Eigen::Dynamic> solver(polynomial);
    for (const auto& root : solver.roots())
      if (std::abs(root.imag()) < 1e-8 && root.real() > 0. && root.real() < 1.) points.push_back(root.real());
  }
  return points;
}
}  // namespace

void TrajectoryJointReplay::Reset() {
  segments_.clear();
  sample_times_.clear();
  output_.setZero();
  min_positions_.setZero();
  max_positions_.setZero();
  time_scale_ = 1.;
  max_velocity_ = max_acceleration_ = max_jerk_ = 0.;
  t_traj_ = 0.;
  t_tail_ = .5;
  planned_ = false;
}

bool TrajectoryJointReplay::Plan(MoveCommand start, MoveCommand goal) {
  Reset();
  if (!goal.joint_replay || goal.joint_replay->size() < 2 || !std::isfinite(goal.joint_replay_duration) || goal.joint_replay_duration < 0. ||
      !std::isfinite(goal.joint_replay_max_velocity) || goal.joint_replay_max_velocity <= 0. || !std::isfinite(goal.joint_replay_max_acceleration) ||
      goal.joint_replay_max_acceleration <= 0. || !std::isfinite(goal.joint_replay_max_jerk) || goal.joint_replay_max_jerk <= 0.)
    return false;
  const auto& points = *goal.joint_replay;
  if (points.front().t != 0. || !points.front().joints.isApprox(start.joint_pos_cmd.head<6>(), 1e-5f) ||
      !points.back().joints.isApprox(goal.joint_pos_cmd.head<6>(), 1e-5f))
    return false;
  for (std::size_t i = 0; i < points.size(); ++i)
    if (!std::isfinite(points[i].t) || !points[i].joints.allFinite() || (i && points[i].t <= points[i - 1].t)) return false;
  const int count = static_cast<int>(points.size()), unknowns = 2 * (count - 2);
  const double source_duration = points.back().t;
  Eigen::Matrix<double, Eigen::Dynamic, 6> velocities = Eigen::MatrixXd::Zero(count, 6);
  Eigen::Matrix<double, Eigen::Dynamic, 6> accelerations = velocities;
  if (unknowns > 0) {
    std::vector<Eigen::Triplet<double>> entries;
    entries.reserve(16 * (count - 1));
    Eigen::Matrix<double, Eigen::Dynamic, 6> rhs = Eigen::MatrixXd::Zero(unknowns, 6);
    Eigen::Matrix3d gram;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) gram(i, j) = 1. / (i + j + 1.);
    // Minimise integrated squared jerk globally. All interior v/a are shared;
    // endpoint v/a are fixed to zero. Normalise time and scale the sparse system.
    for (int i = 0; i + 1 < count; ++i) {
      const double h = (points[i + 1].t - points[i].t) / source_duration;
      Eigen::Matrix<double, 3, 4> w;
      w << -36 * h, -9 * h * h, -24 * h, 3 * h * h, 192 * h, 36 * h * h, 168 * h, -24 * h * h, -180 * h, -30 * h * h, -180 * h, 30 * h * h;
      const Eigen::Matrix<double, 3, 6> base =
          Eigen::Vector3d(60., -360., 360.) * (points[i + 1].joints.cast<double>() - points[i].joints.cast<double>()).transpose();
      const Eigen::Matrix4d local = w.transpose() * gram * w / std::pow(h, 5);
      const Eigen::Matrix<double, 4, 6> local_rhs = -w.transpose() * gram * base / std::pow(h, 5);
      const std::array<int, 4> ids{2 * (i - 1), 2 * (i - 1) + 1, 2 * i, 2 * i + 1};
      for (int j = 0; j < 4; ++j) {
        if (ids[j] < 0 || ids[j] >= unknowns) continue;
        rhs.row(ids[j]) += local_rhs.row(j);
        for (int k = 0; k < 4; ++k)
          if (ids[k] >= 0 && ids[k] < unknowns) entries.emplace_back(ids[j], ids[k], local(j, k));
      }
    }
    Eigen::SparseMatrix<double> system(unknowns, unknowns);
    system.setFromTriplets(entries.begin(), entries.end());
    Eigen::VectorXd scaling(unknowns);
    for (int i = 0; i < unknowns; ++i) {
      if (!std::isfinite(system.coeff(i, i)) || system.coeff(i, i) <= 0.) return false;
      scaling(i) = 1. / std::sqrt(system.coeff(i, i));
    }
    for (int col = 0; col < system.outerSize(); ++col)
      for (Eigen::SparseMatrix<double>::InnerIterator entry(system, col); entry; ++entry)
        entry.valueRef() *= scaling(entry.row()) * scaling(entry.col());
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
    solver.compute(system);
    if (solver.info() != Eigen::Success) return false;
    const Eigen::Matrix<double, Eigen::Dynamic, 6> scaled_rhs = scaling.asDiagonal() * rhs;
    Eigen::Matrix<double, Eigen::Dynamic, 6> solution = solver.solve(scaled_rhs);
    if (solver.info() != Eigen::Success || !solution.allFinite() || (system * solution - scaled_rhs).norm() > 1e-7 * std::max(1., scaled_rhs.norm()))
      return false;
    solution = scaling.asDiagonal() * solution;
    for (int i = 1; i + 1 < count; ++i) {
      velocities.row(i) = solution.row(2 * (i - 1));
      accelerations.row(i) = solution.row(2 * (i - 1) + 1);
    }
  }
  for (int i = 0; i + 1 < count; ++i) {
    Segment segment;
    segment.t = points[i].t;
    segment.dt = points[i + 1].t - points[i].t;
    const double h = segment.dt / source_duration;
    segment.c.col(0) = points[i].joints.cast<double>();
    segment.c.col(1) = h * velocities.row(i).transpose();
    segment.c.col(2) = .5 * h * h * accelerations.row(i).transpose();
    const Eigen::Matrix<double, 6, 1> d = points[i + 1].joints.cast<double>() - segment.c.col(0) - segment.c.col(1) - segment.c.col(2);
    const Eigen::Matrix<double, 6, 1> v = h * velocities.row(i + 1).transpose() - segment.c.col(1) - 2. * segment.c.col(2);
    const Eigen::Matrix<double, 6, 1> a = h * h * accelerations.row(i + 1).transpose() - 2. * segment.c.col(2);
    segment.c.col(3) = 10. * d - 4. * v + .5 * a;
    segment.c.col(4) = -15. * d + 7. * v - a;
    segment.c.col(5) = 6. * d - 3. * v + .5 * a;
    segments_.push_back(segment);
  }
  if (!ComputeBounds()) {
    Reset();
    return false;
  }
  double duration = goal.joint_replay_duration;
  if (duration == 0.)
    duration = source_duration *
               std::max({1., max_velocity_ / .4, std::sqrt(max_acceleration_ / .2), std::cbrt(max_jerk_ / goal.joint_replay_max_jerk)}) * 1.000001;
  const double factor = duration / source_duration;
  for (auto& segment : segments_) {
    segment.t *= factor;
    segment.dt *= factor;
  }
  for (const auto& point : points) sample_times_.push_back(point.t * factor);
  sample_times_.back() = t_traj_ = duration;
  if (goal.joint_replay_duration > 0.) t_tail_ = 0.;
  if (!ComputeBounds() || max_velocity_ > goal.joint_replay_max_velocity || max_acceleration_ > goal.joint_replay_max_acceleration ||
      max_jerk_ > goal.joint_replay_max_jerk) {
    Reset();
    return false;
  }
  time_scale_ = factor;
  planned_ = true;
  Run(0.);
  return true;
}

bool TrajectoryJointReplay::ComputeBounds() {
  max_velocity_ = max_acceleration_ = max_jerk_ = 0.;
  min_positions_.setConstant(std::numeric_limits<double>::infinity());
  max_positions_.setConstant(-std::numeric_limits<double>::infinity());
  for (const auto& segment : segments_) {
    if (!segment.c.allFinite() || !std::isfinite(segment.dt) || segment.dt <= 0.) return false;
    for (int j = 0; j < 6; ++j) {
      const Coefficients c = segment.c.row(j).transpose();
      for (double u : CriticalPoints(c, 1)) {
        const double value = Evaluate(c, u);
        min_positions_(j) = std::min(min_positions_(j), value);
        max_positions_(j) = std::max(max_positions_(j), value);
      }
      for (int derivative = 1; derivative <= 3; ++derivative) {
        double& bound = derivative == 1 ? max_velocity_ : derivative == 2 ? max_acceleration_ : max_jerk_;
        for (double u : CriticalPoints(c, derivative + 1))
          bound = std::max(bound, std::abs(Evaluate(c, u, derivative)) / std::pow(segment.dt, derivative));
      }
    }
  }
  return std::isfinite(max_velocity_) && std::isfinite(max_acceleration_) && std::isfinite(max_jerk_);
}

bool TrajectoryJointReplay::Run(double t) {
  if (!planned_ || !std::isfinite(t)) return false;
  const double elapsed = std::clamp(t, 0., t_traj_);
  auto it = std::upper_bound(segments_.begin(), segments_.end(), elapsed, [](double time, const Segment& segment) { return time < segment.t; });
  if (it != segments_.begin()) --it;
  const double u = std::clamp((elapsed - it->t) / it->dt, 0., 1.);
  output_.setZero();
  for (int j = 0; j < 6; ++j) {
    const Coefficients c = it->c.row(j).transpose();
    for (int derivative = 0; derivative <= 2; ++derivative)
      output_(derivative, j) = static_cast<float>(Evaluate(c, u, derivative) / std::pow(it->dt, derivative));
  }
  if (t <= 0. || t >= t_traj_) output_.bottomRows<2>().setZero();
  return t >= GetTrajectoryTime();
}

}  // namespace cm1_skill
