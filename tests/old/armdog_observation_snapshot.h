#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace utils {

struct PolicyObservationSnapshot {
  double rgb_ts_ms{0.0};
  double odom_ts_ms{0.0};
  int image_width{0};
  int image_height{0};
  std::array<float, 3> odom_xyyaw{{0.0f, 0.0f, 0.0f}};
  std::array<float, 3> base_velocity{{0.0f, 0.0f, 0.0f}};
  std::array<float, 16> wheel_leg_joints{};
  std::vector<uint8_t> rgb;
  std::vector<uint8_t> global_rgb;
  std::vector<uint8_t> front_rgb;
  std::string fallback_reason;
};

}  // namespace utils
