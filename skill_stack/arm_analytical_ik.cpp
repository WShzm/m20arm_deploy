#include "arm_analytical_ik.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace cm1_skill {


namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 2. * kPi;
constexpr double kBaseHeight = .1625;
constexpr double kUpperArm = .35;
constexpr double kElbowX = .091;
constexpr double kElbowZ = .084;
constexpr double kForearm = .244;
// Pose/quaternion inputs in ArmKinematics are float; allow their rounding at
// exact limits, then clamp the candidate and verify the complete FK residual.
constexpr double kLimitTolerance = 1e-6;
constexpr double kPositionTolerance = 2e-6;
constexpr double kRotationTolerance = 4e-6;

Eigen::Matrix3d Rx(double a) { return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitX()).toRotationMatrix(); }
Eigen::Matrix3d Ry(double a) { return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitY()).toRotationMatrix(); }
Eigen::Matrix3d Rz(double a) { return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }

std::vector<double> InRange(double angle, double lower, double upper) {
  std::vector<double> result;
  const int first = static_cast<int>(std::ceil((lower - angle - kLimitTolerance) / kTau));
  const int last = static_cast<int>(std::floor((upper - angle + kLimitTolerance) / kTau));
  for (int turn = first; turn <= last; ++turn)
    result.push_back(std::clamp(angle + turn * kTau, lower, upper));
  return result;
}
}

ArmAnalyticalIK::ArmAnalyticalIK() {
  lower_ << -2.879, -3.1416, 0., -2.618, -1.57, -2.67;
  upper_ << 2.879, 0., 3.49, 2.618, 1.57, 2.67;
}
ArmAnalyticalIK::ArmAnalyticalIK(const JointVector& lower, const JointVector& upper,
                               const Eigen::Vector3d& tool_offset)
    : lower_(lower), upper_(upper), tool_offset_(tool_offset) {
  if (!lower_.allFinite() || !upper_.allFinite() || (lower_.array() > upper_.array()).any() ||
      ((upper_ - lower_).array() > kTau).any())
    throw std::invalid_argument("Invalid analytical IK joint limits");
  if (!tool_offset_.allFinite()) throw std::invalid_argument("Invalid analytical IK tool offset");
}

Eigen::Matrix4d ArmAnalyticalIK::Forward(const JointVector& q) const {
  Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d r02 = Rz(q(0)) * Ry(-q(1));
  const Eigen::Matrix3d r03 = r02 * Ry(-q(2));
  const Eigen::Matrix3d rotation = r03 * Rx(-q(3)) * Ry(-q(4)) * Rx(-q(5));
  result.block<3, 3>(0, 0) = rotation;
  result.block<3, 1>(0, 3) = Eigen::Vector3d(0., 0., kBaseHeight) +
      r02 * Eigen::Vector3d(-kUpperArm, 0., 0.) +
      r03 * Eigen::Vector3d(kElbowX + kForearm, 0., kElbowZ) + rotation * tool_offset_;
  return result;
}

std::vector<double> ArmAnalyticalIK::BaseAxisAngles(double q23, const Eigen::Matrix3d& rotation, double reference) const {
  // Wrist centre lies on the base Z axis: q1 is free. Partition its range at
  // analytic joint-limit/singularity boundaries, then test each interval.
  // W(q1)=Ry(q2+q3)*Rz(-q1)*R_target; every entry is A*cos(q1)+B*sin(q1)+C.
  const auto wrist = [&](double angle) { return (Ry(q23) * Rz(-angle) * rotation).eval(); };
  const Eigen::Matrix3d c = .5 * (wrist(0.) + wrist(kPi));
  const Eigen::Matrix3d a = wrist(0.) - c, b = wrist(kPi / 2.) - c;
  std::vector<double> cuts{lower_(0), upper_(0)};
  auto roots = [&](double x, double y, double z) {
    const double radius = std::hypot(x, y);
    if (radius < 1e-12 || std::abs(z) > radius + 1e-10) return;
    const double phase = std::atan2(y, x), delta = std::acos(std::clamp(-z / radius, -1., 1.));
    for (double angle : {phase - delta, phase + delta}) {
      auto candidates = InRange(angle, lower_(0), upper_(0)); cuts.insert(cuts.end(), candidates.begin(), candidates.end());
    }
  };
  for (double value : {std::cos(lower_(4)), std::cos(upper_(4)), 1., -1.})
    roots(a(0, 0), b(0, 0), c(0, 0) - value);
  for (double limit : {lower_(3), upper_(3)}) {
    const double s = std::sin(limit), t = std::cos(limit);
    roots(s * a(2, 0) - t * a(1, 0), s * b(2, 0) - t * b(1, 0), s * c(2, 0) - t * c(1, 0));
  }
  for (double limit : {lower_(5), upper_(5)}) {
    const double s = std::sin(limit), t = std::cos(limit);
    roots(s * a(0, 2) + t * a(0, 1), s * b(0, 2) + t * b(0, 1), s * c(0, 2) + t * c(0, 1));
  }
  roots(a(1, 0), b(1, 0), c(1, 0)); roots(a(0, 1), b(0, 1), c(0, 1));
  std::sort(cuts.begin(), cuts.end());
  cuts.erase(std::unique(cuts.begin(), cuts.end(), [](double x, double y) { return std::abs(x - y) < 1e-10; }), cuts.end());
  std::vector<double> result = cuts;
  result.push_back(std::clamp(reference, lower_(0), upper_(0)));
  for (size_t i = 1; i < cuts.size(); ++i) result.push_back(.5 * (cuts[i - 1] + cuts[i]));
  return result;
}

std::vector<ArmAnalyticalIK::JointVector> ArmAnalyticalIK::SolveAll(const Eigen::Matrix4d& target, const JointVector& q_ref) const {
  std::vector<JointVector> solutions;
  if (!target.allFinite() || !q_ref.allFinite() ||
      (target.row(3) - Eigen::RowVector4d(0., 0., 0., 1.)).norm() > 1e-8) return solutions;
  const Eigen::Matrix3d input_rotation = target.block<3, 3>(0, 0);
  if ((input_rotation.transpose() * input_rotation - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
      std::abs(input_rotation.determinant() - 1.) > 1e-5) return solutions;
  const Eigen::Matrix3d rotation = Eigen::Quaterniond(input_rotation).normalized().toRotationMatrix();
  const Eigen::Vector3d position = target.block<3, 1>(0, 3);
  const Eigen::Vector3d centre = position - rotation * tool_offset_ - Eigen::Vector3d(0., 0., kBaseHeight);
  const double radial = std::hypot(centre.x(), centre.y());
  const double length = std::hypot(kElbowX + kForearm, kElbowZ);
  const double beta = std::atan2(kElbowZ, kElbowX + kForearm);
  // |w|^2=L1^2+L2^2-2*L1*L2*cos(q3+beta).
  const double cosine = (kUpperArm * kUpperArm + length * length - centre.squaredNorm()) / (2. * kUpperArm * length);
  if (cosine < -1. - 1e-6 || cosine > 1. + 1e-6) return solutions;
  const double elbow = std::acos(std::clamp(cosine, -1., 1.));
  const bool base_singular = radial < 1e-7;

  auto append = [&](const JointVector& q) {
    if (!q.allFinite() || (q.array() < lower_.array()).any() || (q.array() > upper_.array()).any()) return;
    const Eigen::Matrix4d actual = Forward(q);
    if ((actual.block<3, 1>(0, 3) - position).norm() > kPositionTolerance ||
        (actual.block<3, 3>(0, 0) - rotation).norm() > kRotationTolerance) return;
    for (const auto& known : solutions) if ((known - q).norm() < 1e-7) return;
    solutions.push_back(q);
  };
  for (int shoulder = 0; shoulder < (base_singular ? 1 : 2); ++shoulder) {
    const double signed_radius = shoulder ? -radial : radial;
    for (double phi : {elbow, -elbow}) {
      for (double q3 : InRange(phi - beta, lower_(2), upper_(2))) {
        const double phase = std::atan2(length * std::sin(phi), -kUpperArm + length * std::cos(phi));
        for (double q2 : InRange(std::atan2(centre.z(), signed_radius) - phase, lower_(1), upper_(1))) {
          const auto base_angles = base_singular ? BaseAxisAngles(q2 + q3, rotation, q_ref(0)) :
              InRange(std::atan2(centre.y(), centre.x()) + shoulder * kPi, lower_(0), upper_(0));
          for (double q1 : base_angles) {
            JointVector q; q << q1, q2, q3, 0., 0., 0.;
            const Eigen::Matrix3d w = Ry(q2 + q3) * Rz(-q1) * rotation;
            const double sine = std::hypot(w(0, 1), w(0, 2));
            if (sine < 1e-6 && w(0, 0) > 0.) {
              // q5=0: only q4+q6 is observable. Project the reference onto
              // that line while respecting both joint limits.
              if (lower_(4) > 0. || upper_(4) < 0.) continue;
              const double sum = -std::atan2(w(2, 1), w(1, 1));
              for (double total : InRange(sum, lower_(3) + lower_(5), upper_(3) + upper_(5))) {
                const double lo = std::max(lower_(3), total - upper_(5));
                const double hi = std::min(upper_(3), total - lower_(5));
                if (lo > hi) continue;
                q(3) = std::clamp(.5 * (q_ref(3) + total - q_ref(5)), lo, hi);
                q(4) = 0.; q(5) = std::clamp(total - q(3), lower_(5), upper_(5));
                append(q);
              }
            } else {
              // W=Rx(-q4)*Ry(-q5)*Rx(-q6); both XYX Euler branches.
              const double bend = std::atan2(sine, w(0, 0));
              for (double sign : {1., -1.}) {
                auto wrist4 = InRange(-std::atan2(sign * w(1, 0), -sign * w(2, 0)), lower_(3), upper_(3));
                auto wrist5 = InRange(-sign * bend, lower_(4), upper_(4));
                auto wrist6 = InRange(-std::atan2(sign * w(0, 1), sign * w(0, 2)), lower_(5), upper_(5));
                for (double q4 : wrist4) for (double q5 : wrist5) for (double q6 : wrist6) {
                  q(3) = q4; q(4) = q5; q(5) = q6; append(q);
                }
              }
            }
          }
        }
      }
    }
  }
  std::stable_sort(solutions.begin(), solutions.end(), [&](const JointVector& a, const JointVector& b) {
    return (a - q_ref).squaredNorm() < (b - q_ref).squaredNorm();
  });
  return solutions;
}

bool ArmAnalyticalIK::Solve(const Eigen::Matrix4d& target, JointVector& q) const {
  auto solutions = SolveAll(target, q);
  if (solutions.empty()) return false;
  q = solutions.front(); return true;
}
bool ArmAnalyticalIK::Solve(const Eigen::Matrix4f& target, Eigen::Matrix<float, 6, 1>& q) const {
  JointVector result = q.cast<double>();
  if (!Solve(target.cast<double>().eval(), result)) return false;
  q = result.cast<float>(); return true;
}

}  // namespace cm1_skill
