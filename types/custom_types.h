#ifndef _CUSTOM_TYPES_H_
#define _CUSTOM_TYPES_H_

#include "common_types.h"

namespace types {
enum RobotName {
    X30 = 0,
    P50,
    Lite3,
    M20,
    CD1,
    K7,
    K8,
    K9,
    Piper,
    M20Arm,
    CM1,
};

enum RobotType {
    Quadruped = 0,
    QuadrupedWheel,
    Manipulator,
    QuadrupedArm,
    QuadrupedWheelArm,
};

inline RobotType GetRobotTypeByName(RobotName robot_name) {
    if (int(robot_name) <= int(RobotName::Lite3)) {
        return RobotType::Quadruped;
    } else if (int(robot_name) <= int(RobotName::M20)) {
        return RobotType::QuadrupedWheel;
    } else if (int(robot_name) <= int(RobotName::K7)) {
        return RobotType::Manipulator;
    }
    return RobotType::Manipulator;
}

enum RobotMotionState {
    WaitingForStand = 0,
    StandingUp = 1,
    JointDamping = 2,
    StartDamping = 3,
    LieDown = 4,
    RLControlMode = 6,
    RL2ControlMode = 7,
    Reset = 8,
    CarMove = 16,
    ChunkControl = 17,
    Grasp,
    SkillBridge = 20,
    Recovery4678 = 21,
    Recovery678 = 22,
    Recovery78 = 23,
    Recovery8 = 24,
};

// 任务编号；数值与外部协议保持一致。
enum class TaskId : int {
    kStop = 0,
    kVlaTask64 = 64,
    kVlaTask65 = 65,
    kVlaLongTask = 100,
};

enum RobotGaitType {
    ComplexTerrain = 1,
    Platform80 = 2,
    FORWARD = 3,
    STAND = 8,
    BIPEDAL = 4,
    INV_BIPEDAL = 5,
    FAST = 9,
    FLIP = 6,
    JUMP = 7,
};

enum StateName {
    kInvalid = -1,
    kIdle = 0,
    kStandUp = 1,
    kJointDamping = 2,
    kStartDamping = 3,
    kLieDown = 4,
    kRLControl = 6,
    kRL2Control = 7,
    kReset = 8,
    kCarMove = 16,
    kChunkControl = 17,
    kGrasp,
    kSkillBridge = 20,
    kRecovery4678 = 21,
    kRecovery678 = 22,
    kRecovery78 = 23,
    kRecovery8 = 24,
};

enum RemoteCommandType {
    kKeyBoard = 0,
    kRetroid,
    kSkydroid,
    kDDS,
};

inline std::string GetAbsPath() {
    char buffer[PATH_MAX];
    if (getcwd(buffer, sizeof(buffer)) != NULL) {
        return std::string(buffer);
    }
    return "";
}
};  // namespace types

#endif  // _CUSTOM_TYPES_H_
