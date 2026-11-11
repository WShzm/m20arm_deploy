#ifndef MANIPULATION_PERCEPTION_H_
#define MANIPULATION_PERCEPTION_H_

#include <mutex>
#include <functional>
#include <optional>

#include "drdds/core/drdds_core.h"
#include "manipulation_types.h"
#include "skill_types.h"

namespace cm1_skill {


class Perception {
 public:
  using ResultPublisher = std::function<void(const SkillReport&)>;
  explicit Perception(bool enable_dds = true, ResultPublisher publisher = {});

  void Clear();
  // Absolute targets are in the camera optical frame. Task 5 takes a base_link increment.
  bool ExecuteTask(int task_id, std::optional<Eigen::Matrix<double, 6, 1>> pose = std::nullopt);
  bool ReceiveSkillRequest(const std::string& json);
  bool TakeSkillRequest(SkillRequest& request);
  void SetSkillReady(bool ready, bool has_gripper);
  void ReportSkill(SkillReport report);
  SkillReport GetSkillReport();
  SkillReport GetLastSubmission();
  bool ClaimDirectMotion();
  void ReleaseDirectMotion();

 private:
  bool SubmitTask(SkillRequest request, std::string parse_error = {});
  void Emit(const SkillReport& report);

  std::mutex mutex_;
  std::optional<SkillRequest> pending_skill_;
  SkillReport skill_report_, last_submission_;
  std::uint64_t next_request_id_ = 1;
  std::uint64_t next_event_id_ = 1;
  bool skill_ready_ = false, has_gripper_ = false;
  bool skill_reserved_ = false, direct_reserved_ = false;
  ResultPublisher result_publisher_;
  std::mutex publication_mutex_;
  // Destroy the subscriber first so callbacks can still publish during teardown.
  std::unique_ptr<ChannelString> skill_result_pub_, skill_sub_;
};


}  // namespace cm1_skill
#endif  // MANIPULATION_PERCEPTION_H_
