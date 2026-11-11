#include "planning_worker.h"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace cm1_skill {


PlanningWorker::PlanningWorker(int dof_num, bool enable_dds) : dof_num_(dof_num), perception_(enable_dds) {
  if (dof_num_ < 6)
    throw std::invalid_argument("CM1 planning feedback requires at least six arm joints");
}

void PlanningWorker::Start() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_) return;
  perception_.Clear();
  PlanningState initial;
  initial.q = initial.dq = Eigen::VectorXf::Zero(dof_num_);
  state_buffer_.Start(initial);
  running_ = true;
}

void PlanningWorker::Stop() {
  std::lock_guard<std::mutex> lock(mutex_);
  running_ = false;
  state_buffer_.Stop();
  perception_.SetSkillReady(false, false);
  perception_.Clear();
}

void PlanningWorker::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  perception_.Clear();
  state_buffer_.Clear();
}

bool PlanningWorker::PublishPlanningState(const PlanningState& state) {
  if (!std::isfinite(state.t) || state.q.size() != dof_num_ || state.dq.size() != dof_num_ ||
      !state.q.allFinite() || !state.dq.allFinite() || !state.tcp_actual.allFinite() ||
      state.tcp_actual.tail<4>().norm() < 1e-8f) return false;
  return state_buffer_.TryPublish(state);
}

bool PlanningWorker::TryGetLatestPlanningState(PlanningState& state) {
  return state_buffer_.TryRead(state);
}

bool PlanningWorker::TakeSkillRequest(SkillRequest& request) {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_ && perception_.TakeSkillRequest(request);
}

void PlanningWorker::SetSkillReady(bool ready, bool has_gripper) {
  std::lock_guard<std::mutex> lock(mutex_);
  perception_.SetSkillReady(ready && running_, has_gripper);
}

}  // namespace cm1_skill
