// 编解码参考 full_body_inference。
#include "vla_protocol.hpp"
#include "json.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string_view>

namespace manipulator {
namespace {
class Writer {
 public:
  const std::vector<std::uint8_t>& data() const { return data_; }

  void Map(std::uint32_t size) {
    if (size <= 15) {
      Byte(static_cast<std::uint8_t>(0x80U | size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xde);
      U16(static_cast<std::uint16_t>(size));
    } else {
      Byte(0xdf);
      U32(size);
    }
  }

  void Array(std::uint32_t size) {
    if (size <= 15) {
      Byte(static_cast<std::uint8_t>(0x90U | size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xdc);
      U16(static_cast<std::uint16_t>(size));
    } else {
      Byte(0xdd);
      U32(size);
    }
  }

  void String(std::string_view value) {
    const auto size = static_cast<std::uint32_t>(value.size());
    if (size <= 31) {
      Byte(static_cast<std::uint8_t>(0xa0U | size));
    } else if (size <= std::numeric_limits<std::uint8_t>::max()) {
      Byte(0xd9);
      Byte(static_cast<std::uint8_t>(size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xda);
      U16(static_cast<std::uint16_t>(size));
    } else {
      Byte(0xdb);
      U32(size);
    }
    Bytes(value.data(), value.size());
  }

  void Binary(const void* value, std::size_t size) {
    if (size <= std::numeric_limits<std::uint8_t>::max()) {
      Byte(0xc4);
      Byte(static_cast<std::uint8_t>(size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xc5);
      U16(static_cast<std::uint16_t>(size));
    } else if (size <= std::numeric_limits<std::uint32_t>::max()) {
      Byte(0xc6);
      U32(static_cast<std::uint32_t>(size));
    } else {
      throw VlaProtocolError("msgpack 二进制数据过大");
    }
    Bytes(value, size);
  }

  void BinaryKey(std::string_view key) { Binary(key.data(), key.size()); }

  void Boolean(bool value) { Byte(value ? 0xc3 : 0xc2); }

  void Unsigned(std::uint64_t value) {
    if (value <= 0x7f) {
      Byte(static_cast<std::uint8_t>(value));
    } else if (value <= std::numeric_limits<std::uint8_t>::max()) {
      Byte(0xcc);
      Byte(static_cast<std::uint8_t>(value));
    } else if (value <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xcd);
      U16(static_cast<std::uint16_t>(value));
    } else if (value <= std::numeric_limits<std::uint32_t>::max()) {
      Byte(0xce);
      U32(static_cast<std::uint32_t>(value));
    } else {
      Byte(0xcf);
      U64(value);
    }
  }

  void Float64(double value) {
    Byte(0xcb);
    std::uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    U64(bits);
  }

  void NumpyUInt8(const std::vector<uint8_t>& image) {
    constexpr std::size_t expected =
        3 * 224 * 224;
    if (image.size() != expected) {
      throw VlaProtocolError("图像必须为 RGB 格式，形状为 (224,224,3)");
    }
    NumpyHeader("|u1", {224, 224, 3},
                image.data(), image.size());
  }

  void NumpyFloat32(const float* values, std::size_t count,
                    const std::vector<std::size_t>& shape) {
    NumpyHeader("<f4", shape, values, count * sizeof(float));
  }

  void NumpyFloat64(const double* values, std::size_t count,
                    const std::vector<std::size_t>& shape) {
    NumpyHeader("<f8", shape, values, count * sizeof(double));
  }

 private:
  void NumpyHeader(std::string_view dtype,
                   const std::vector<std::size_t>& shape, const void* bytes,
                   std::size_t byte_count) {
    Map(4);
    BinaryKey("__ndarray__");
    Boolean(true);
    BinaryKey("data");
    Binary(bytes, byte_count);
    BinaryKey("dtype");
    String(dtype);
    BinaryKey("shape");
    Array(static_cast<std::uint32_t>(shape.size()));
    for (const std::size_t dimension : shape) {
      Unsigned(dimension);
    }
  }

  void Byte(std::uint8_t value) { data_.push_back(value); }

  void Bytes(const void* value, std::size_t size) {
    const auto* first = static_cast<const std::uint8_t*>(value);
    data_.insert(data_.end(), first, first + size);
  }

  void U16(std::uint16_t value) {
    Byte(static_cast<std::uint8_t>((value >> 8U) & 0xffU));
    Byte(static_cast<std::uint8_t>(value & 0xffU));
  }

  void U32(std::uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8) {
      Byte(static_cast<std::uint8_t>((value >> shift) & 0xffU));
    }
  }

  void U64(std::uint64_t value) {
    for (int shift = 56; shift >= 0; shift -= 8) {
      Byte(static_cast<std::uint8_t>((value >> shift) & 0xffU));
    }
  }

  std::vector<std::uint8_t> data_;
};

class Reader {
 public:
  explicit Reader(const std::vector<std::uint8_t>& data) : data_(data) {}

  bool empty() const { return offset_ == data_.size(); }

  bool Boolean() { return Byte() == 0xc3; }

  std::uint32_t MapSize() {
    const std::uint8_t code = Byte();
    if ((code & 0xf0U) == 0x80U) {
      return code & 0x0fU;
    }
    if (code == 0xde) {
      return U16();
    }
    if (code == 0xdf) {
      return U32();
    }
    throw VlaProtocolError("msgpack 数据应为映射");
  }

  std::uint32_t ArraySize() {
    const std::uint8_t code = Byte();
    if ((code & 0xf0U) == 0x90U) {
      return code & 0x0fU;
    }
    if (code == 0xdc) {
      return U16();
    }
    if (code == 0xdd) {
      return U32();
    }
    throw VlaProtocolError("msgpack 数据应为数组");
  }

  std::string TextOrBinary() {
    const std::uint8_t code = Byte();
    std::uint32_t size = 0;
    if ((code & 0xe0U) == 0xa0U) {
      size = code & 0x1fU;
    } else if (code == 0xd9 || code == 0xc4) {
      size = Byte();
    } else if (code == 0xda || code == 0xc5) {
      size = U16();
    } else if (code == 0xdb || code == 0xc6) {
      size = U32();
    } else {
      throw VlaProtocolError("msgpack 数据应为字符串或二进制");
    }
    Need(size);
    std::string result(reinterpret_cast<const char*>(data_.data() + offset_),
                       size);
    offset_ += size;
    return result;
  }

  std::vector<std::uint8_t> Binary() {
    const std::uint8_t code = Byte();
    std::uint32_t size = 0;
    if (code == 0xc4) {
      size = Byte();
    } else if (code == 0xc5) {
      size = U16();
    } else if (code == 0xc6) {
      size = U32();
    } else {
      throw VlaProtocolError("msgpack 数据应为二进制");
    }
    Need(size);
    std::vector<std::uint8_t> result(data_.begin() + offset_,
                                     data_.begin() + offset_ + size);
    offset_ += size;
    return result;
  }

  std::uint64_t Unsigned() {
    const std::uint8_t code = Byte();
    if (code <= 0x7f) {
      return code;
    }
    switch (code) {
      case 0xcc:
        return Byte();
      case 0xcd:
        return U16();
      case 0xce:
        return U32();
      case 0xcf:
        return U64();
      default:
        throw VlaProtocolError("msgpack 数据应为非负整数");
    }
  }

  double Number() {
    const std::uint8_t code = Byte();
    if (code <= 0x7f) return static_cast<double>(code);
    if (code >= 0xe0)
      return static_cast<double>(static_cast<std::int8_t>(code));
    switch (code) {
      case 0xca: {
        const std::uint32_t bits = U32();
        float value = 0.f;
        std::memcpy(&value, &bits, sizeof(value));
        return static_cast<double>(value);
      }
      case 0xcb: {
        const std::uint64_t bits = U64();
        double value = 0.0;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
      }
      case 0xcc: return static_cast<double>(Byte());
      case 0xcd: return static_cast<double>(U16());
      case 0xce: return static_cast<double>(U32());
      case 0xcf: return static_cast<double>(U64());
      case 0xd0: return static_cast<double>(static_cast<std::int8_t>(Byte()));
      case 0xd1: return static_cast<double>(static_cast<std::int16_t>(U16()));
      case 0xd2: return static_cast<double>(static_cast<std::int32_t>(U32()));
      case 0xd3: return static_cast<double>(static_cast<std::int64_t>(U64()));
      default: throw VlaProtocolError("msgpack 数值类型无效");
    }
  }

  void Skip(unsigned depth = 0) {
    if (depth > 64) throw VlaProtocolError("msgpack 嵌套层数过多");
    const std::uint8_t code = Peek();
    if (code <= 0x7f || code >= 0xe0 || code == 0xc0 || code == 0xc2 ||
        code == 0xc3) {
      ++offset_;
      return;
    }
    if ((code & 0xe0U) == 0xa0U) {
      ++offset_;
      SkipBytes(code & 0x1fU);
      return;
    }
    if ((code & 0xf0U) == 0x90U) {
      ++offset_;
      for (std::uint32_t i = 0; i < (code & 0x0fU); ++i) Skip(depth + 1);
      return;
    }
    if ((code & 0xf0U) == 0x80U) {
      ++offset_;
      for (std::uint32_t i = 0; i < (code & 0x0fU); ++i) {
        Skip(depth + 1);
        Skip(depth + 1);
      }
      return;
    }

    ++offset_;
    switch (code) {
      case 0xc4:
      case 0xd9:
        SkipBytes(Byte());
        return;
      case 0xc5:
      case 0xda:
        SkipBytes(U16());
        return;
      case 0xc6:
      case 0xdb:
        SkipBytes(U32());
        return;
      case 0xca:
      case 0xce:
      case 0xd2:
        SkipBytes(4);
        return;
      case 0xcb:
      case 0xcf:
      case 0xd3:
        SkipBytes(8);
        return;
      case 0xcc:
      case 0xd0:
        SkipBytes(1);
        return;
      case 0xcd:
      case 0xd1:
        SkipBytes(2);
        return;
      case 0xdc: {
        const std::uint32_t size = U16();
        for (std::uint32_t i = 0; i < size; ++i) Skip(depth + 1);
        return;
      }
      case 0xdd: {
        const std::uint32_t size = U32();
        for (std::uint32_t i = 0; i < size; ++i) Skip(depth + 1);
        return;
      }
      case 0xde: {
        const std::uint32_t size = U16();
        for (std::uint32_t i = 0; i < size; ++i) {
          Skip(depth + 1);
          Skip(depth + 1);
        }
        return;
      }
      case 0xdf: {
        const std::uint32_t size = U32();
        for (std::uint32_t i = 0; i < size; ++i) {
          Skip(depth + 1);
          Skip(depth + 1);
        }
        return;
      }
      default:
        throw VlaProtocolError("跳过字段时遇到不支持的 msgpack 类型");
    }
  }

 private:
  std::uint8_t Peek() {
    Need(1);
    return data_[offset_];
  }

  std::uint8_t Byte() {
    Need(1);
    return data_[offset_++];
  }

  std::uint16_t U16() {
    const auto high = Byte();
    const auto low = Byte();
    return (static_cast<std::uint16_t>(high) << 8U) | low;
  }

  std::uint32_t U32() {
    std::uint32_t result = 0;
    for (int i = 0; i < 4; ++i) result = (result << 8U) | Byte();
    return result;
  }

  std::uint64_t U64() {
    std::uint64_t result = 0;
    for (int i = 0; i < 8; ++i) result = (result << 8U) | Byte();
    return result;
  }

  void Need(std::size_t count) const {
    if (count > data_.size() - offset_) {
      throw VlaProtocolError("msgpack 数据不完整");
    }
  }

  void SkipBytes(std::size_t count) {
    Need(count);
    offset_ += count;
  }

  const std::vector<std::uint8_t>& data_;
  std::size_t offset_{0};
};

struct NumpyArray {
  std::string dtype;
  std::vector<std::size_t> shape;
  std::vector<std::uint8_t> bytes;
};

NumpyArray ReadNumpyArray(Reader& reader) {
  NumpyArray result;
  bool marker = false;
  const std::uint32_t fields = reader.MapSize();
  for (std::uint32_t i = 0; i < fields; ++i) {
    const std::string key = reader.TextOrBinary();
    if (key == "__ndarray__") {
      marker = reader.Boolean();
    } else if (key == "data") {
      result.bytes = reader.Binary();
    } else if (key == "dtype") {
      result.dtype = reader.TextOrBinary();
    } else if (key == "shape") {
      const std::uint32_t rank = reader.ArraySize();
      if (rank != 2) throw VlaProtocolError("动作数组必须为二维");
      result.shape.reserve(rank);
      for (std::uint32_t d = 0; d < rank; ++d) {
        result.shape.push_back(static_cast<std::size_t>(reader.Unsigned()));
      }
    } else {
      reader.Skip();
    }
  }
  if (!marker || result.dtype.empty() || result.shape.empty()) {
    throw VlaProtocolError("msgpack-numpy 数组封装无效");
  }
  return result;
}

double ReadServerInferMs(Reader& reader) {
  const std::uint32_t fields = reader.MapSize();
  double infer_ms = 0.0;
  bool found = false;
  for (std::uint32_t i = 0; i < fields; ++i) {
    const std::string key = reader.TextOrBinary();
    if (key == "infer_ms") {
      if (found) throw VlaProtocolError("server_timing 中存在重复的 infer_ms");
      infer_ms = reader.Number();
      found = true;
    } else {
      reader.Skip();
    }
  }
  if (found && (!std::isfinite(infer_ms) || infer_ms < 0.0))
    throw VlaProtocolError("server_timing.infer_ms 无效");
  return infer_ms;
}

template <typename T>
std::vector<VlaAction> ConvertActions(const NumpyArray& array) {
  if (array.shape.size() != 2 || array.shape[1] != 7) {
    throw VlaProtocolError("OpenPI 动作形状必须为 (N,7)");
  }
  if (array.shape[0] == 0 || array.shape[0] > 512)
    throw VlaProtocolError("动作步数无效");
  const std::size_t value_count = array.shape[0] * array.shape[1];
  if (array.bytes.size() != value_count * sizeof(T)) {
    throw VlaProtocolError("OpenPI 动作字节数与数组形状不匹配");
  }
  std::vector<VlaAction> actions(array.shape[0]);
  for (std::size_t row = 0; row < actions.size(); ++row) {
    for (std::size_t column = 0; column < 7; ++column) {
      T value{};
      const std::size_t offset = (row * 7 + column) * sizeof(T);
      std::memcpy(&value, array.bytes.data() + offset, sizeof(T));
      const double converted = static_cast<double>(value);
      if (!std::isfinite(converted) || std::abs(converted) > std::numeric_limits<float>::max()) {
        throw VlaProtocolError("OpenPI 返回了非有限动作值");
      }
      actions[row][column] = static_cast<float>(converted);
    }
  }
  return actions;
}

}  // namespace

std::vector<uint8_t> EncodeVlaObservation(const VlaObservation& observation) {
    if (!observation.arm_gripper.allFinite() || !observation.arm_torque.allFinite() ||
        !observation.wheel_leg_joints.allFinite() || !std::isfinite(observation.timestamp_ms) ||
        observation.arm_gripper[6] < 0.f || observation.arm_gripper[6] > 1.f)
        throw VlaProtocolError("观测状态无效");
    Writer writer;
    writer.Map(7);
    writer.String("images");
    writer.Map(3);
    const char* keys[] = {"observation.images.global_rgb", "observation.images.wrist_rgb",
                          "observation.images.front_rgb"};
    for (size_t i = 0; i < 3; ++i) {
        writer.String(keys[i]);
        writer.NumpyUInt8(observation.images[i]);
    }
    writer.String("observation/arm_gripper");
    writer.NumpyFloat32(observation.arm_gripper.data(), 7, {7});
    writer.String("observation/wheel_leg_joints");
    writer.NumpyFloat32(observation.wheel_leg_joints.data(), 16, {16});
    writer.String("observation/arm_torque");
    writer.NumpyFloat32(observation.arm_torque.data(), 6, {6});
    writer.String("obs_timestamp"); writer.Float64(observation.timestamp_ms);
    writer.String("obs_control_tick"); writer.Unsigned(observation.control_tick);
    writer.String("prompt"); writer.String(observation.prompt);
    return writer.data();
}

VlaServerInfo DecodeVlaMetadata(const std::vector<uint8_t>& payload,
                                int action_code, const std::string& prompt) {
    const auto metadata = nlohmann::json::from_msgpack(payload);
    auto require = [&](bool valid, const char* reason) {
        if (!valid) throw VlaProtocolError(std::string("服务端元数据不匹配：") + reason);
    };
    require(metadata.at("action_protocol") == "arm_gripper_absolute_v1", "action_protocol");
    require(metadata.at("observation_schema") == "rl_deploy_turn_knob_press_button_3cam_v1", "observation_schema");
    require(metadata.at("camera_mode") == "triple", "camera_mode");
    if (metadata.at("atomic_action_code").get<int>() != action_code)
        throw VlaProtocolError("服务端任务码不匹配：收到=" +
            std::to_string(metadata.at("atomic_action_code").get<int>()) + " 期望=" + std::to_string(action_code));
    require(metadata.at("arm_output_representation") == "absolute", "arm_output_representation");
    require(metadata.at("gripper_observation_convention") == "1_open_0_closed", "observation gripper");
    require(metadata.at("gripper_convention") == "1_open_0_closed", "client gripper");
    require(metadata.at("state_normalization") == "quantile", "state_normalization");
    require(metadata.at("action_normalization") == "quantile", "action_normalization");
    require(metadata.at("client_raw_state_dim") == 29 && metadata.at("state_dim") == 13,
            "原始状态维度应为 29，模型状态维度应为 13");
    require(metadata.at("action_dim") == 7 && metadata.at("control_hz") == 15, "action_dim/control_hz");
    require(!metadata.value("rtc_enabled", false), "当前不支持 RTC");
    require(metadata.value("arm_gripper_state_history_steps", 0) == 0, "当前不支持历史状态输入");
    const std::vector<std::string> order = {"arm_joint_1", "arm_joint_2", "arm_joint_3",
        "arm_joint_4", "arm_joint_5", "arm_joint_6", "gripper"};
    const auto state_order = metadata.at("state_order").get<std::vector<std::string>>();
    require(state_order.size() == 13 && std::equal(order.begin(), order.end(), state_order.begin()), "state_order");
    require(metadata.at("action_order").get<std::vector<std::string>>() == order, "action_order");
    VlaServerInfo result;
    result.action_horizon = metadata.at("action_horizon").get<int>();
    require(result.action_horizon == 50, "动作步数应为 50");
    result.prompt = metadata.at("training_prompt").get<std::string>();
    require(!result.prompt.empty() && (prompt.empty() || prompt == result.prompt), "training_prompt");
    const std::string convention = metadata.at("server_action_gripper_convention").get<std::string>();
    require(convention == "0_open_1_closed" || convention == "1_open_0_closed", "action gripper");
    result.invert_action_gripper = convention == "0_open_1_closed";
    require(metadata.at("orin_action_gripper_adapter") ==
        (result.invert_action_gripper ? "invert_1_minus_x" : "identity"), "gripper adapter mismatch");
    return result;
}

VlaActionResponse DecodeVlaActions(const std::vector<uint8_t>& payload,
                                   const VlaServerInfo& server) {
    Reader reader(payload);
    const auto fields = reader.MapSize();
    NumpyArray array;
    VlaActionResponse result;
    bool found = false;
    for (uint32_t i = 0; i < fields; ++i) {
        const std::string key = reader.TextOrBinary();
        if (key == "actions") {
            if (found) throw VlaProtocolError("响应中存在重复的 actions 字段");
            array = ReadNumpyArray(reader);
            found = true;
        } else if (key == "server_timing") {
            result.server_infer_ms = ReadServerInferMs(reader);
        } else reader.Skip();
    }
    if (!reader.empty() || !found) throw VlaProtocolError("动作响应无效或缺少 actions 字段");
    if (array.shape.size() != 2 || array.shape[0] != static_cast<size_t>(server.action_horizon))
        throw VlaProtocolError("动作步数与握手声明不匹配");
    if (array.dtype == "<f4") result.actions = ConvertActions<float>(array);
    else if (array.dtype == "<f8") result.actions = ConvertActions<double>(array);
    else throw VlaProtocolError("不支持的动作数据类型：" + array.dtype);
    for (auto& action : result.actions) {
        if (action[6] < -0.05f || action[6] > 1.05f) throw VlaProtocolError("夹爪动作超出允许范围");
        action[6] = std::clamp(action[6], 0.f, 1.f);
        if (server.invert_action_gripper) action[6] = 1.f - action[6];
    }
    return result;
}
}  // namespace manipulator
