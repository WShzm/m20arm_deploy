#include "vr_data.h"

namespace Trajectory {

Eigen::Matrix4d     VrData::vr_pos_L_           = Eigen::Matrix4d::Identity();
std::atomic<double> VrData::left_grip_          = 0.0;
std::atomic<double> VrData::left_trigger_       = 0.0;
std::atomic<bool>   VrData::left_primarybtn_    = false;
std::atomic<bool>   VrData::left_secondarybtn_  = false;
std::atomic<bool>   VrData::left_axis_click     = false;
std::vector<double> VrData::left_axis_          = {0.0, 0.0};

Eigen::Matrix4d     VrData::vr_pos_R_           = Eigen::Matrix4d::Identity();
std::atomic<double> VrData::right_grip_         = 0.0;
std::atomic<double> VrData::right_trigger_      = 0.0;
std::atomic<bool>   VrData::right_primarybtn_   = false;
std::atomic<bool>   VrData::right_secondarybtn_ = false;
std::atomic<bool>   VrData::right_axis_click    = false;
std::vector<double> VrData::right_axis_         = {0.0, 0.0};
std::atomic<uint64_t> VrData::right_update_cnt_ = 0;

std::array<Eigen::Matrix4d, 24> VrData::body_pos_ = [] {
  std::array<Eigen::Matrix4d, 24> arr{};
  for(auto &v : arr) {
    v = Eigen::Matrix4d::Identity();
  }
  return arr;
}();

std::map<std::string, Eigen::Matrix4d> VrData::tracker_pos_;

VrData::VrData() { }
VrData::~VrData() { }

void VrData::ShowAllControllerData() {
  std::cout << "================== VR DATA ==================" << std::endl;
  std::cout << "================= Right Controller DATA =================" << std::endl;
  {
    std::lock_guard<std::mutex> lock(rightPoseMutex_);
    std::cout << "Right Pose Matrix (vr_pos_R_):\n"<< vr_pos_R_ << std::endl;
  }
  std::cout << " Right Grip:" << right_grip_.load() << std::endl
            << " Right Trigger:" << right_trigger_.load() << std::endl
            << " Right Primary Button:" << right_primarybtn_.load() << std::endl
            << " Right Secondary Button:" << right_secondarybtn_.load() << std::endl
            << " Right Axis Click:" << right_axis_click.load() << std::endl
            << " Right Axis: [" << right_axis_[0] << ", " << right_axis_[1] << "]" << std::endl;

  std::cout << "================= Left Controller DATA ==================" << std::endl;
  {
    std::lock_guard<std::mutex> lock(leftPoseMutex_);
    std::cout << "Left Pose Matrix (vr_pos_L_):\n" << vr_pos_L_ << std::endl;
  }
  std::cout << " Left Grip:" << left_grip_.load() << std::endl
            << " Left Trigger:" << left_trigger_.load() << std::endl
            << " Left Primary Button:" << left_primarybtn_.load() << std::endl
            << " Left Secondary Button:" << left_secondarybtn_.load() << std::endl
            << " Left Axis Click:" << left_axis_click.load() << std::endl
            << " Left Axis: [" << left_axis_[0] << ", " << left_axis_[1] << "]" << std::endl;
}

void VrData::ShowTrackerData() {
  std::cout << "================== VR DATA ==================" << std::endl;
  std::cout << "================ Tracker Data ==================" << std::endl;
  if (tracker_pos_.empty()) {
    std::cout << "Map is empty. No tracker data to display." << std::endl;
    return;
  }
  for(const auto& tracker : tracker_pos_) {
    const std::string& sn = tracker.first;
    const Eigen::Matrix4d pos = tracker.second;
    std::cout << "\nKey (SN): **" << sn << "**" << std::endl;
    std::cout << "Pose (Matrix 4x4):\n" << pos << std::endl;
    std::cout << "----------------------------------------" << std::endl;
  }
}

void VrData::SetLeftData(const Eigen::Matrix4d& pos, 
                          const double& grip, 
                          const double& trigger, 
                          const bool& primarybtn, 
                          const bool& secondarybtn, 
                          const bool& axis_click, 
                          const std::vector<double>& axis) {
  {
    std::lock_guard<std::mutex> lock(leftPoseMutex_);
    vr_pos_L_ = pos;
  }
  left_grip_.store(grip);
  left_trigger_.store(trigger);
  left_primarybtn_.store(primarybtn);
  left_secondarybtn_.store(secondarybtn);
  left_axis_click.store(axis_click);
  if (axis.size() == 2) {
    left_axis_[0] = axis[0];
    left_axis_[1] = axis[1];
  } else {
    left_axis_[0] = 0;
    left_axis_[1] = 0;
    std::cerr << "left axis size wrong" << std::endl;
  }     
}

void VrData::SetRightData(const Eigen::Matrix4d& pos, 
                           const double& grip, 
                           const double& trigger, 
                           const bool& primarybtn, 
                           const bool& secondarybtn, 
                           const bool& axis_click, 
                           const std::vector<double>& axis) {
  {
    std::lock_guard<std::mutex> lock(rightPoseMutex_);
    vr_pos_R_ = pos;
  }
  right_grip_.store(grip);
  right_trigger_.store(trigger);
  right_primarybtn_.store(primarybtn);
  right_secondarybtn_.store(secondarybtn);
  right_axis_click.store(axis_click);
  right_update_cnt_.fetch_add(1, std::memory_order_relaxed);
  if (axis.size() == 2) {
    right_axis_[0] = axis[0];
    right_axis_[1] = axis[1];
  } else {
    right_axis_[0] = 0;
    right_axis_[1] = 0;
    std::cerr << "right axis size wrong" << std::endl;
  }
}

void VrData::SetLeftData(const std::string& poseStr, const double& grip, const double& trigger, const bool& primarybtn, const bool& secondarybtn, const bool& axis_click, const std::vector<double>& axis) {
  Eigen::Matrix4d pose = stringToMatrix4d(poseStr);
  SetLeftData(pose, grip, trigger, primarybtn, secondarybtn, axis_click, axis);
}
void VrData::SetRightData(const std::string& poseStr, const double& grip, const double& trigger, const bool& primarybtn, const bool& secondarybtn, const bool& axis_click, const std::vector<double>& axis) {
  Eigen::Matrix4d pose = stringToMatrix4d(poseStr);
  SetRightData(pose, grip, trigger, primarybtn, secondarybtn, axis_click, axis);
}

void VrData::SetBodyData(BodyTrackerRole index, const std::string& poseStr) {
  std::lock_guard<std::mutex> lock(bodyPoseMutex_);
  body_pos_[index] = stringToMatrix4d(poseStr);
}

void VrData::SetTrackerData(const std::string& index, const std::string& pos) {
  std::lock_guard<std::mutex> lock(trackerPoseMutex_);
  tracker_pos_[index] = stringToMatrix4d(pos);
}

Eigen::Matrix4d VrData::stringToMatrix4d(const std::string& poseStr) {
  std::stringstream ss(poseStr);
  std::string value;
  std::vector<double> v;
  v.reserve(7);

  while (std::getline(ss, value, ',')) {
      v.push_back(std::stod(value));
  }

  if (v.size() < 7) {
    std::cerr << "stringToMatrix4d poseStr size < 7" << std::endl;
    return Eigen::Matrix4d::Identity();
  }

  Eigen::Vector3d translation(v[0], v[1], v[2]);
  Eigen::Quaterniond quat(v[6], v[3], v[4], v[5]);

  Eigen::Matrix4d mat = Eigen::Matrix4d::Identity();
  mat.block<3, 3>(0, 0) = quat.toRotationMatrix();
  mat.block<3, 1>(0, 3) = translation;

  return mat;
}

void OnPXREAClientCallback(void* context, PXREAClientCallbackType type, int status, void* userData) {
  switch (type) {
    case PXREAServerConnect:
      std::cout << "server connect" << std::endl;
      break;
    case PXREAServerDisconnect:
      std::cout << "server disconnect" << std::endl;
      break;
    case PXREADeviceFind:
      std::cout << "device find" << (const char*)userData << std::endl;
      break;
    case PXREADeviceMissing:
      std::cout << "device missing" << (const char*)userData << std::endl;
      break;
    case PXREADeviceConnect:
      std::cout << "device connect" << (const char*)userData << status << std::endl;
      break;
    case PXREADeviceStateJson: {
      auto &dsj = *((PXREADevStateJson*)userData);
      try {
        json data = json::parse(dsj.stateJson);
        if (data.contains("value")) {
          auto value = json::parse(data["value"].get<std::string>());
          // std::cout << value << std::endl;
          // Left Controller
          if (value["Controller"].contains("left")) {
            auto &left = value["Controller"]["left"];
            // std::lock_guard<std::mutex> lock(VrData::leftPoseMutex_);
            VrData::SetLeftData(left["pose"].get<std::string>(),
                                left["grip"].get<double>(),
                                left["trigger"].get<double>(),
                                left["primaryButton"].get<bool>(),
                                left["secondaryButton"].get<bool>(),
                                left["axisClick"].get<bool>(),
                                std::vector<double>{ left["axisX"].get<double>(), left["axisY"].get<double>() });
          }
          // Right Controller
          if (value["Controller"].contains("right")) {
            auto &right = value["Controller"]["right"];
            // std::lock_guard<std::mutex> lock(VrData::rightPoseMutex_);
            VrData::SetRightData(right["pose"].get<std::string>(),
                                 right["grip"].get<double>(),
                                 right["trigger"].get<double>(),
                                 right["primaryButton"].get<bool>(),
                                 right["secondaryButton"].get<bool>(),
                                 right["axisClick"].get<bool>(),
                                 std::vector<double>{ right["axisX"].get<double>(), right["axisY"].get<double>() });
          }
          // // Full Body Tracker
          // if(value["Body"].contains("joints")) {
          //   auto &joints = value["Body"]["joints"];
          //   int count = joints.size();
          //   if(count != 24) {
          //     std::cerr << "Warning: Expected 24 body joints, but got " << count << std::endl;
          //   } else {
          //     for(int i = 0; i < 24; i++) {
          //       auto &j = joints[i]; 
          //       auto p_vals = stringToPoseArray(j["p"].get<std::string>());
          //       if (p_vals.size() == 7) {
          //         BodyJointsPose[i] = p_vals;
          //       }
          //     }
          //   }
          // }

          // tracker
          if (value.contains("Motion") && value["Motion"].contains("joints")) {
            auto& joints = value["Motion"]["joints"];
            for (auto& joint : joints) {
              VrData::SetTrackerData(joint["sn"].get<std::string>(), joint["p"].get<std::string>());
            }
          }

        }
      }
      catch (const json::exception &e) {
        std::cerr << "JSON parse error: " << e.what() << std::endl;
      }
    }
    break;
  }
}

} // namespace Trajectory