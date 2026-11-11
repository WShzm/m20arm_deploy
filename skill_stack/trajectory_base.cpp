#include "trajectory_base.h"

namespace cm1_skill {


TrajectoryBase::TrajectoryBase() : logger_("Manipulation") { t_traj_ = 0.; }

TrajectoryBase::~TrajectoryBase() {}

double TrajectoryBase::GetTrajectoryTime() const { return t_traj_ + t_tail_; }

}  // namespace cm1_skill
