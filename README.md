# m20arm_deploy

CM1 机械臂 C++ 部署程序。通过 DRDDS 接收机器人状态和三路 ROS2 图像，通过 WebSocket 请求 OpenPI 服务，在本地合并、插值并执行动作 chunk。

## 编译与运行

在工程根目录执行：

```bash
mkdir -p build && cd build
cmake ..
make -j4
# 生成可安装目录复制到目标机器
make install
./install/bin/m20arm_deploy
```

仿真将 `BUILD_SIM` 改为 `ON`。`BUILD_PLATFORM` 可指定 `arm` 或 `x86`，默认自动检测。

主要依赖：Eigen3、Boost.System、OpenCV、Pinocchio、HDF5、drdds、log4cplus 及工程第三方库；仿真需要 MuJoCo。RealSense SDK 为可选依赖，当前 ChunkControl 使用图像话题。

默认安装到 `build/install`，使用 Makefile 时也可执行 `cd build && make install`。普通编译不执行安装，可将整个 `install` 目录复制到目标机器：

```text
install/
├── bin/m20arm_deploy
├── config/
│   ├── config.toml
│   └── log.properties
└── model/CM1/      # URDF、MJCF 及关联资源
```

程序启动时将工作目录切到可执行文件所在目录，读取 `../config` 和 `../model/CM1`，日志运行时生成在 `../log`。目标机器需已有运行依赖库。模型参数位于顶层 CMake，修改后重新构建；TOML 修改后重启生效。部署包配置位于 `install/config`。

## 实机操作

1. 启动推理服务，修改 `config/config.toml` 的 `host`、`port`、任务码和 prompt，任务码须匹配服务端。
2. 启动相机：

   ```bash
   bash scripts/run_realsense_triple.sh
   ```

   默认三路彩色图像为 640×480、30 Hz，深度关闭。
3. 启动 `m20arm_deploy`，按 `z`，等待 `prepare motion done`，再按 `v` 推理；再次按 `v` 停止并回位，两次按键间隔超过 1.5 秒。

`main.cpp` 默认使用 DDS 控制（domain 0，网卡 `eno1`）；键盘操作时以 `CM1_COMMAND_INTERFACE=keyboard` 启动。部署时确认网卡配置。

| 按键 | 功能 |
|---|---|
| `z` | 从 Reset / Idle 进入 ChunkControl，抬臂；skill_bridge 中返回 ChunkControl |
| `v` | 开始推理 / 停止并回位 |
| `4` / `6` / `7` / `8` | 在 ChunkControl 中自动执行回退序列 4678 / 678 / 78 / 8（推理中需先按 `v` 中止；回位或观察位运动途中可预选，以最后一次为准） |
| `g` | 从 ChunkControl 进入 skill_bridge，等待 cm1_api 客户端提交技能请求（见 [README_SKILL_BRIDGE.md](README_SKILL_BRIDGE.md)） |
| `d` | 从 ChunkControl / skill_bridge 切到 Reset，收臂 |
| `x` | 从 Reset / ChunkControl / skill_bridge 切到 Idle |
| `r` | 从任意状态请求关节阻尼，结束后进入 Idle |

推理失败后的技能回退：直接按 `4/6/7/8` 自动执行对应回退序列（4678 为开门→旋钮→按钮→关门，678、78、8 从相应检测节点开始）；或按 `g` 进入 skill_bridge 后由 cm1_api 客户端提交技能请求。各检测节点先到统一观察位取新帧。回退的实机接触动作需现场确认后执行。细节见 [README_SKILL_BRIDGE.md](README_SKILL_BRIDGE.md)。

## 状态机

```mermaid
graph TD
    Start[程序启动] --> Reset
    Reset -- "z / ChunkControl" --> ChunkControl[ChunkControlState]
    Reset -- "x / WaitingForStand" --> Idle
    Idle -- "z / ChunkControl" --> ChunkControl
    Idle -- "d / Reset" --> Reset
    ChunkControl -- "x / WaitingForStand" --> Idle
    ChunkControl -- "d / Reset" --> Reset
    ChunkControl -- "g / 数字键 4·6·7·8" --> SkillBridge[skill_bridge / 回退序列]
    SkillBridge -- "z / ChunkControl" --> ChunkControl
    SkillBridge -- "d / Reset" --> Reset
    SkillBridge -- "x / WaitingForStand" --> Idle
    Reset -- "r / 安全模式" --> JointDamping
    Idle -- "r / 安全模式" --> JointDamping
    ChunkControl -- "r / 安全模式" --> JointDamping
    SkillBridge -- "r / 安全模式" --> JointDamping
    JointDamping -- "至少 3 秒且安全模式解除" --> Idle
```

Reset 收臂并保持；Idle 仅提供重力补偿；JointDamping 提供阻尼。ChunkControlState 内部流程：

```mermaid
graph LR
    Prepare[进入后抬臂] --> Ready[保持准备姿态]
    Ready -- "按 v / DDS 任务" --> Observe[移动到统一观察位并采集门参考]
    Observe -- "采集成功" --> Infer[回预备位并请求执行 chunk]
    Observe -- "失败 / 取消" --> Ready
    Infer -- "检测成功 / 定时结束 / 手动中止 / 故障" --> Return[保持 0.25 秒并用 3 秒回位]
    Return --> Settle[保持准备姿态 1 秒]
    Settle --> Result[发布任务结果]
    Result --> Ready
```

按 `v` 或收到 DDS 任务后，控制器先移动到统一观察位（夹爪打开）采集门把手参考，成功后回预备位开始推理；采集失败或取消则回预备位、不开始推理，可重按 `v` 重试或按数字键选择回退序列。观察位运动与回位均带稳定判据，轨迹结束后约 8 秒仍未稳定会保持最后目标并打印逐关节诊断。

所有任务从会话启动计时。收到当前会话的检测成功消息或达到设定时长（默认 65 秒）即按成功结束。结束后保持 0.25 秒、用 3 秒回位、再保持 1 秒并发布结果。夹爪统一以 3 rad/s 回位，随后保持准备姿态。

## 配置与接口

| TOML 分组 | 内容 |
|---|---|
| `[client]` | 地址、端口、请求超时和观测年龄 |
| `[camera]` | 三路话题、图像年龄和同步阈值 |
| `[execution]` | 准备姿态、chunk 超时 |
| `[task]` | 默认任务码、执行时长、prompt |

DDS 控制模式下，在准备姿态待命时，`/atomic_action_kind` 收到任务 ID 即启动，执行中收到 `0` 则中止。接单至回位完成期间的新任务丢弃。回位后通过 `/atomic_task_result` 发布 `1` 或 `0`，人工停止和动作故障记为失败。服务端策略切换及任务 100 到策略 64 的映射尚未接入。

### 任务成功检测

执行端启动每次任务时发送检测会话，并直接开始 VLA 执行。需要检测时，在下发任务前于同一 DDS 域启动 `vla_task_monitor/scripts/main.py` 的会话模式，并确保模型判断的成功条件对应任务终点。

| 话题 | 方向 | `std_msgs/msg/Int64MultiArray.data` |
|---|---|---|
| `/vla_task_monitor/session` | 执行端 → 检测端 | `[session_id, task_id, 1]` 启动，末项为 `0` 时结束检测 |
| `/vla_task_monitor/success` | 检测端 → 执行端 | `[session_id, task_id]`，执行端校验两项后停止 VLA 并回位 |

遥操和采集源码保留，当前未启用独立遥操、采集状态。

## 本地仿真

使用 `BUILD_SIM=ON` 构建，并启动模拟服务端：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
python3 tests/mock_chunk_server.py
```

TOML 的服务地址设为 `127.0.0.1`，另开终端运行仿真程序，按 `z`、`v` 测试。模拟服务端验证观测收发和动作执行，不运行真实 VLA 模型。依赖和选项见 [tests/README.md](tests/README.md)。
