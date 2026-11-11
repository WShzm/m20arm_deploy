#ifndef MANIPULATION_PLANNING_WORKER_H_
#define MANIPULATION_PLANNING_WORKER_H_

#include <condition_variable>
#include <mutex>
#include <optional>
#include <vector>

#include "perception.h"
#include "manipulation_types.h"

namespace cm1_skill {


// Latest successful value, with optional consumption/wakeup for a worker.
// Start/Clear/Stop are lifecycle operations. Hot-path access never waits for
// this mutex. Copying T is still ordinary C++ code, not a hard-real-time guarantee.
template <typename T>
class LatestStateBuffer {
 public:
  void Start(const T& initial) {
    std::lock_guard<std::mutex> lock(mutex_);
    value_ = initial;
    available_ = pending_ = false;
    running_ = true;
  }

  void Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    available_ = pending_ = false;
  }

  void Stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      running_ = available_ = pending_ = false;
    }
    condition_.notify_all();
  }

  bool TryPublish(const T& value) {
    {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) return false;
      if (!running_) return false;
      value_ = value;
      available_ = pending_ = true;
    }
    condition_.notify_one();
    return true;
  }

  // Failed reads leave the output unchanged. TryRead does not consume.
  bool TryRead(T& value) {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return false;
    if (!available_) return false;
    value = value_;
    return true;
  }

  bool TryTake(T& value) {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return false;
    if (!pending_) return false;
    value = value_;
    pending_ = false;
    return true;
  }

  // Waiting for new work is intentional; the publisher uses TryPublish.
  bool WaitTake(T& value) {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [this] { return !running_ || pending_; });
    if (!running_) return false;
    value = value_;
    pending_ = false;
    return true;
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  T value_{};
  bool running_ = false, available_ = false, pending_ = false;
};

class PlanningWorker {
 public:
  explicit PlanningWorker(int dof_num, bool enable_dds = true);
  int GetDoF() const { return dof_num_; }

  void Start();
  void Stop();
  void Clear();

  bool PublishPlanningState(const PlanningState& state);
  bool TryGetLatestPlanningState(PlanningState& state);
  Perception& GetPerception() { return perception_; }
  bool TakeSkillRequest(SkillRequest& request);
  void SetSkillReady(bool ready, bool has_gripper);

 private:
  const int dof_num_;
  Perception perception_;
  std::mutex mutex_;
  LatestStateBuffer<PlanningState> state_buffer_;
  bool running_ = false;

};


}  // namespace cm1_skill
#endif  // MANIPULATION_PLANNING_WORKER_H_
