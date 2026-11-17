#ifndef _VRDATA_H_
#define _VRDATA_H_

#include <Eigen/Dense>
#include <json.hpp>
#include <mutex>
#include <iostream>
#include "PXREARobotSDK.h"
#include <atomic>

using json = nlohmann::json;

namespace Trajectory {

// // 身体追踪模式下全身关节枚举
enum BodyTrackerRole
{
  Pelvis = 0,           // Pelvis
  LEFT_HIP = 1,         // Left hip
  RIGHT_HIP = 2,        // Right hip
  SPINE1 = 3,           // Spine
  LEFT_KNEE = 4,        // Left knee
  RIGHT_KNEE = 5,       // Right knee
  SPINE2 = 6,           // Spine
  LEFT_ANKLE = 7,       // Left ankle
  RIGHT_ANKLE = 8,      // Right ankle
  SPINE3 = 9,           // Spine
  LEFT_FOOT = 10,       // Left foot
  RIGHT_FOOT = 11,      // Right foot
  NECK = 12,            // Neck
  LEFT_COLLAR = 13,     // Left collarbone
  RIGHT_COLLAR = 14,    // Right collarbone
  HEAD = 15,            // Head
  LEFT_SHOULDER = 16,   // Left shoulder
  RIGHT_SHOULDER = 17,  // Right shoulder
  LEFT_ELBOW = 18,      // Left elbow
  RIGHT_ELBOW = 19,     // Right elbow
  LEFT_WRIST = 20,      // Left wrist
  RIGHT_WRIST = 21,     // Right wrist
  LEFT_HAND = 22,       // Left hand
  RIGHT_HAND = 23       // Right hand
};

class VrData {
public:
  static Eigen::Matrix4d      vr_pos_L_;
  static Eigen::Matrix4d      vr_pos_R_;
  static std::atomic<double>  left_grip_;
  static std::atomic<double>  left_trigger_;
  static std::atomic<bool>    left_primarybtn_;
  static std::atomic<bool>    left_secondarybtn_;
  static std::atomic<bool>    left_axis_click;
  static std::vector<double>  left_axis_;

  static std::atomic<double>  right_grip_;
  static std::atomic<double>  right_trigger_;
  static std::atomic<bool>    right_primarybtn_;
  static std::atomic<bool>    right_secondarybtn_;
  static std::atomic<bool>    right_axis_click;
  static std::vector<double>  right_axis_;

  static std::array<Eigen::Matrix4d, 24> body_pos_;

  static std::map<std::string, Eigen::Matrix4d> tracker_pos_;

  // 每次收到右手数据时递增，用于检测数据是否刷新
  static std::atomic<uint64_t> right_update_cnt_;

  inline static std::mutex leftPoseMutex_;
  inline static std::mutex rightPoseMutex_;
  inline static std::mutex trackerPoseMutex_;
  inline static std::mutex bodyPoseMutex_;
public:
  VrData();
  ~VrData();

  static void ShowAllControllerData();
  static void ShowTrackerData();
  static void SetLeftData(const Eigen::Matrix4d& pos, 
                          const double& grip, 
                          const double& trigger, 
                          const bool& primarybtn, 
                          const bool& secondarybtn, 
                          const bool& axis_click, 
                          const std::vector<double>& axis);

  static void SetRightData(const Eigen::Matrix4d& pos, 
                           const double& grip, 
                           const double& trigger, 
                           const bool& primarybtn, 
                           const bool& secondarybtn, 
                           const bool& axis_click, 
                           const std::vector<double>& axis);
  static void SetLeftData(const std::string& poseStr, const double& grip, const double& trigger, const bool& primarybtn, const bool& secondarybtn, const bool& axis_click, const std::vector<double>& axis);
  static void SetRightData(const std::string& poseStr, const double& grip, const double& trigger, const bool& primarybtn, const bool& secondarybtn, const bool& axis_click, const std::vector<double>& axis);

  static void SetBodyData(BodyTrackerRole index, const std::string& poseStr);

  static void SetTrackerData(const std::string& index, const std::string& pos);
private:

  // json中解析的坐标转换成Matrix4d，包含坐标转换
  static Eigen::Matrix4d stringToMatrix4d(const std::string& poseStr);
};

void OnPXREAClientCallback(void* context, PXREAClientCallbackType type, int status, void* userData);

} // namespace Trajectory

#endif  // _VRDATA_H_