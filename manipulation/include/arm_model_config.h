#pragma once

#include <array>
#include <filesystem>
#include <string>

#include <Eigen/Dense>

#ifndef ARM_MODEL_NAME
#define ARM_MODEL_NAME "CM1_Manipulator_URDF"
#endif

#ifndef ARM_URDF_RELATIVE_PATH
#define ARM_URDF_RELATIVE_PATH "model/CM1_Manipulator_URDF/urdf/CM1_Manipulator_URDF.urdf"
#endif

#ifndef ARM_URDF_PATH
#define ARM_URDF_PATH "../model/CM1_Manipulator_URDF/urdf/CM1_Manipulator_URDF.urdf"
#endif

#ifndef ARM_TOOL_PARENT_FRAME
#define ARM_TOOL_PARENT_FRAME "J6_Link"
#endif

#ifndef ARM_LOCKED_JOINT_NAME
#define ARM_LOCKED_JOINT_NAME "J7"
#endif

#ifndef ARM_EE_OFFSET_X
#define ARM_EE_OFFSET_X 0.123
#endif

#ifndef ARM_EE_OFFSET_Y
#define ARM_EE_OFFSET_Y 0.0
#endif

#ifndef ARM_EE_OFFSET_Z
#define ARM_EE_OFFSET_Z 0.0
#endif

namespace arm_model_config {

inline const char* ModelName() { return ARM_MODEL_NAME; }
inline const char* UrdfRelativePath() { return ARM_URDF_RELATIVE_PATH; }
inline const char* UrdfPath() { return ARM_URDF_PATH; }
inline const char* ToolParentFrame() { return ARM_TOOL_PARENT_FRAME; }
inline const char* LockedJointName() { return ARM_LOCKED_JOINT_NAME; }

inline Eigen::Vector3d ToolOffsetDouble() {
  return Eigen::Vector3d(ARM_EE_OFFSET_X, ARM_EE_OFFSET_Y, ARM_EE_OFFSET_Z);
}

inline Eigen::Vector3f ToolOffsetFloat() {
  return Eigen::Vector3f(static_cast<float>(ARM_EE_OFFSET_X),
                         static_cast<float>(ARM_EE_OFFSET_Y),
                         static_cast<float>(ARM_EE_OFFSET_Z));
}

inline std::filesystem::path ResolveUrdfPath() {
  const std::filesystem::path configured_path(UrdfPath());
  if (std::filesystem::exists(configured_path)) {
    return configured_path;
  }

  const std::filesystem::path relative_path(UrdfRelativePath());
  const std::filesystem::path cwd = std::filesystem::current_path();
  const std::array<std::filesystem::path, 3> bases = {
      cwd,
      cwd.parent_path(),
      cwd.parent_path().parent_path(),
  };

  for (const auto& base : bases) {
    if (base.empty()) continue;
    const std::filesystem::path candidate = base / relative_path;
    if (std::filesystem::exists(candidate)) {
      return candidate;
    }
  }

  return configured_path;
}

}  // namespace arm_model_config
