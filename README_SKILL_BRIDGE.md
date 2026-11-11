# CM1 技能回退（skill_bridge）说明

本文说明 cm1_deploy（m20arm_deploy）新增的 `skill_bridge` 状态，以及 cm1_api 客户端模式。用途：OpenPI/VLA 推理未完成某个接触任务时，操作员中止推理、机械臂回到预备位姿，再通过按键进入技能状态，由 cm1_api 提交确定性技能请求（例如“按绿色按钮 → 关门”）。

> 当前版本已完成编译与静态/冒烟验证，尚未在实机运动验证。所有接触动作必须现场确认后执行。

## 1. 系统组成

```
┌────────────────────┐        DDS domain 0        ┌─────────────────────┐
│ cm1_api（另开终端） │ ── /CM1/SKILL/REQUEST ──▶ │ m20arm_deploy        │
│ 视觉服务 8000       │ ◀─ /CM1/SKILL/RESULT ──  │ skill_bridge 状态    │
│ main.py / test_*.py │                          │ skill_stack（cm1_skill）│
└────────────────────┘                            └─────────────────────┘
```

- 机器人侧 `m20arm_deploy` 常驻运行，负责状态机、硬件接口与技能执行；技能栈以 `cm1_skill` 命名空间静态库形式并入（`skill_stack/`）。
- 客户端 `cm1_api` 只负责检测（HTTP）与技能请求（DDS），不再启动第二个控制器。
- 视觉服务监听 `8000`，技能请求/结果走 DDS 话题（非仿真 domain 0，网卡 `eno1`）。

## 2. 状态机与按键

状态：`Reset(8)`、`Idle/WaitingForStand(0)`、`JointDamping(2)`、`ChunkControl(17)`、`SkillBridge(20)`。

```
Reset --z--> ChunkControl --g--> SkillBridge --z--> ChunkControl
  |                |                  |
  x                d                  d
  ▼                ▼                  ▼
 Idle            Reset              Reset
任意状态 --r--> JointDamping
```

按键（键盘接口）：

| 按键 | 状态 | 功能 |
|---|---|---|
| `z` | Reset / Idle | 进入 ChunkControl，抬臂到 `config.toml` 的 `prepared_pose` |
| `v` | ChunkControl | 开始推理；再次按下中止并回位（间隔需大于 1.5 秒） |
| `g` | ChunkControl | 手动进入 SkillBridge（需另开终端运行 cm1_api 客户端） |
| `4` | ChunkControl | 选择回退序列 4678（开门→旋钮→按钮→关门），自动执行一轮 |
| `6` | ChunkControl | 选择回退序列 678（旋钮→按钮→关门） |
| `7` | ChunkControl | 选择回退序列 78（按钮→关门） |
| `8` | ChunkControl | 选择回退序列 8（关门） |
| `z` | SkillBridge | 返回 ChunkControl（会重新抬臂到预备位姿） |
| `d` | SkillBridge / ChunkControl | 回到 Reset（收臂） |
| `x` | SkillBridge / Reset / ChunkControl | 回到 Idle |
| `r` | 任意 | 请求关节阻尼，结束后进入 Idle |

控制接口选择：`main.cpp` 默认 DDS；键盘操作时以环境变量启动：

```bash
CM1_COMMAND_INTERFACE=keyboard ./m20arm_deploy
```

DDS 控制下也可进入技能/回退状态：向 `/ARM_STATE` 发送 MotionState，状态码 `20`（skill_bridge）、`21`–`24`（对应数字键 4/6/7/8 的回退序列）。数字键在推理运行时会提示先按 `v`；回位或观察位运动期间按下会排队，当前运动结束后自动切换并启动客户端。

`SkillBridge` 进入时启动 `PlanningWorker`/`MotionControlWorker` 并开启技能服务；退出时停止并取消进行中的技能（结果 `Cancelled`）。`safe_control_mode != 0` 或执行状态为 `Error` 时自动切到 `JointDamping`。

## 3. 构建与安装

```bash
cd ~/zh2/st2/cm1_deploy
python3 ~/zh2/st2/sync_cm1_skill.py
```

安装产物（`build_skill/install/`）：

```
bin/m20arm_deploy
config/config.toml
config/log.properties
config/wrist_cam_tf.json      # camera → cm1_J6_Link 的 4x4 齐次矩阵（键 "wrist"）
scripts/1_smoothed_joint.csv  # task 8 关节回放（t,j1..j6）
model/CM1/urdf/CM1_with_gripper.urdf
```

程序启动时把工作目录切到可执行文件所在目录，按 `../config`、`../scripts`、`../model` 读取资源，因此必须使用完整安装目录运行。

依赖：Eigen3、Boost.System、OpenCV、HDF5、drdds、log4cplus、orocos-kdl、Pinocchio（含 urdfdom）。

## 4. 按键回退流程

1. 按 z 进入预备观测位。
2. 按 v，控制器持位并采集闭门把手参考，成功后开始推理。
3. 失败时再次按 v 中止推理并回位。
4. 按 4、6、7、8，分别自动执行 4678、678、78、8。回位未完成时等待完成后切换。
5. 每次进入执行一轮，日志在 `/tmp/cm1-recovery-控制器PID-状态码.log` 和 `cm1_api/runs/`。按 z 返回预备状态，按 d 回 Reset，按 r 进入阻尼。

按 g 保留手动 SkillBridge 服务入口。手动客户端调用 task8 若未携带本轮门参考，将使用旧的技能4和技能7历史依赖。

## 5. cm1_api 客户端模式

`run_cm1.sh` 模式一览：

| 命令 | 作用 |
|---|---|
| `bash run_cm1.sh 7-8 --client-only` | 客户端模式：7→8（按钮→关门） |
| `bash run_cm1.sh 6-7-8 --client-only` | 客户端模式：一次检测旋钮+按钮，再关门 |
| `bash run_cm1.sh open_door --client-only` | 客户端模式：单发 task 4（带检测） |
| `bash run_cm1.sh turn_knob --client-only` | 客户端模式：单发 task 6 |
| `bash run_cm1.sh press_button --client-only` | 客户端模式：单发 task 7 |
| `bash run_cm1.sh close_door --client-only` | 客户端模式：单发 task 8 |
| `bash run_cm1.sh full --client-only` | 客户端模式：4→6→7→8 |
| `bash run_cm1.sh --vision-only` | 只起视觉服务，Ctrl+C 退出 |
| `bash run_cm1.sh --check --client-only` | 只做环境/模型检查 |

客户端模式行为：

- 不启动相机（使用机器人侧已运行的图像话题），不启动 `rl_deploy`；
- 仍使用 `runs/cm1-launch.lock` 防止并发启动，并自动清理残留视觉服务；
- 启动 8000 视觉服务，就绪后直接运行 `main.py`，日志在 `runs/launch.XXXXXXXX/skill.log`；
- 非客户端模式下若检测到 `m20arm_deploy` 正在运行会拒绝启动，避免双控制器。

图片回放（无实物验证检测链路）：

```bash
CM1_REPLAY=/path/frame.npz bash run_cm1.sh --vision-only
CM1_REPLAY=/path/frame.npz bash run_cm1.sh 7-8 --client-only
```

`main.py` 步骤语义：`--steps` 逗号分隔；`6,7` 连续时会用同一帧检测并一次提交，单独的 `7` 使用绿色按钮实时检测；`8` 在配置 CM1_RECOVERY_REFERENCE 时传递门参考并重检测把手，否则发送旧任务号请求。`--auto` 会先等待 `/quadruped_approach_done`。

## 6. 技能与依赖

| task_id | 技能 | 目标/依赖 |
|---|---|---|
| 1 | Approach | 相机帧 `target_pose` |
| 2 / 3 | 开/闭夹爪 | 无 |
| 4 | OpenDoor | 相机帧 `target_pose`（门把手）；成功后保存门基座目标与开门圆弧终点 |
| 5 | MoveRelative | `delta_target_pose`（base_link，3 或 6 维） |
| 6 | TurnKnob | 相机帧 `target_pose`（旋钮）；保存观察帧供 task 7 复用 |
| 7 | PressButton | 相机帧 `target_pose`（绿色按钮）。同一状态会话内有 task 6 观察帧时复用之，否则使用当前腕部相机外参实时解析 |
| 8 | CloseDoor | 旧调用要求本会话 task4 与 task7 成功；数字键回退携带本轮两份门参考及新检测把手；不接受 `target_pose` |
| 9 | MoveSequence | `target_poses` + `cycles` + `pause_seconds` |
| 10 | Observe | 无目标参数；移动到固定观察位并打开夹爪，到位稳定后成功 |

关键约束：

- 旧task8请求使用同一技能会话中的技能4门参考和技能7成功标志。数字键回退使用推理前记录的显式参考，关门前重新检测把手并核对。
- 工作线程停止会清除旧会话参考。推理前采集的本轮参考独立保留，跨state传递。新一轮v采集会清除上一轮参考。
- 技能执行期间不接受第二个请求（返回 `busy`）；状态未就绪时返回 `not_ready`。

## 7. DDS 接口

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/CM1/SKILL/REQUEST` | `std_msgs::msg::String` | 客户端 → 控制器 | JSON 技能请求 |
| `/CM1/SKILL/RESULT` | `std_msgs::msg::String` | 控制器 → 客户端 | 仅终态（Succeeded/Failed/Cancelled/Rejected） |
| `/ARM_STATE` | MotionState | 控制端 → 控制器 | 状态切换（0/8/2/17/20–24） |
| `/atomic_action_kind` | StdMsgInt32 | 控制端 → 控制器 | VLA 任务号 |
| `/atomic_task_result` | StdMsgInt32 | 控制器 → 控制端 | VLA 结果 1/0 |

请求 JSON：

```json
{
  "task_id": 7,
  "frame_id": "camera",
  "target_pose": [x, y, z, roll, pitch, yaw]
}
```

- `target_pose` 为相机光学帧，单位 m/rad，旋转顺序 `R = Rz(yaw) * Ry(pitch) * Rx(roll)`；`frame_id` 可省略，若提供则带绝对目标时必须为 `camera`，否则为 `base_link`。
- task5使用 `delta_target_pose`（base_link）。回退task8使用 `closed_door_reference`、`open_door_reference` 和 `observed_open_handle`，详见回退流程一节。
- 请求体上限 64 KiB。
- task 7 可选 `camera_reference`（`task6_observation` 默认或 `current`）、`button_height_offset_m`（±0.03，默认 0.015）、`button_press_distance_m`（0.045–0.09，默认 0.09）、`button_approach_distance_m`（0.05–0.08，默认 0.05）。
- task 8 回退参考键为 `closed_door_reference`、`open_door_reference`（base XYZ/RPY）和 `observed_open_handle`（当前相机 XYZ，3 维）。

结果 JSON：

```json
{"request_id": 12, "task_id": 7, "status": "Succeeded", "message": ""}
```

## 8. 运行时文件与日志

- `config/wrist_cam_tf.json`：camera → `cm1_J6_Link` 的 4x4 齐次矩阵，键 `wrist`；缺失或非刚体变换会拒绝带相机目标的技能。
- `scripts/1_smoothed_joint.csv`：task 8 关节回放，表头 `t,j1,j2,j3,j4,j5,j6`，时间严格递增。
- `model/CM1/urdf/CM1_with_gripper.urdf`：六轴运动学 + 锁定夹爪的合并模型。
- 运行日志：`../log/`（控制器）、`cm1_api/runs/launch.XXXXXXXX/`（启动/视觉/技能日志）。

## 9. 故障排查

| 现象 | 处理 |
|---|---|
| 请求返回 `not_ready` | 确认已按 `g` 进入 skill_bridge，且等待 1 个控制周期 |
| 请求返回 `busy` | 上一任务仍在执行，等待结果或退出状态取消 |
| `Camera target transform failed` | 检查 `config/wrist_cam_tf.json` 与当前腕部相机安装 |
| `Task 8 requires ... task 4` | 检查是否走了未携带显式参考的旧请求；数字键回退需要先通过v采集本轮门参考 |
| task 8 报 CSV 错误 | 检查 `scripts/1_smoothed_joint.csv` 路径、表头、时间与限位 |
| 客户端连不上技能服务 | 检查 DDS domain 0、网卡 `eno1`、ROS_DOMAIN_ID=0 |
| 视觉服务启动失败 | 检查 8000 端口、相机话题、venv 与模型路径 |
| 启动报“已有 run_cm1.sh 运行” | 脚本会自动清理残留持锁进程；若为控制器则拒绝清理，需先安全停止 |

## 10. 安全须知

- 面板断电后方可进行插拔/接触操作；人在机械臂扫掠范围外。
- 控制器持有时禁止启动第二个控制器（cm1_api 非客户端模式会检查并拒绝）。
- 急停使用现场独立断动力回路；此桥接程序未接入其他流程的 STOP 文件。
- 技能动作属于接触作业，首次运行必须现场确认路径、速度与夹爪状态。
- 数字键进入回退state后会自动提交技能。操作者应确认现场条件后按键。

## 11. 已知限制

- 独立回退关门要求本轮v采集成功，并通过当前把手位置核对。
- 技能执行器退出时清空会话内历史；本轮推理前采集的门参考保存在运行上下文中，跨回退状态保留，客户端通过显式参考恢复关门。
- 当前核对打开后的把手位置，预测圆弧沿用既有技能几何。门的实际运动偏离该几何时会拒绝关门，需要现场检查。
- 新增四条回退的实机运动尚未验收；夹爪和既有 press_button 的实机验收状态见下文。

## 12. 相关文件

| 路径 | 说明 |
|---|---|
| `skill_stack/` | 技能栈源码（`cm1_skill` 命名空间）与 CMake |
| `state_machine/mani_data_collect/skill_bridge_state.hpp` | 新状态实现 |
| `state_machine/mani_data_collect/manipulator_state_machine.hpp` | 状态注册与转移 |
| `interface/user_command/keyboard_interface.hpp` | 按键 `g` 与 SkillBridge 分支 |
| `interface/user_command/dds_interface.hpp` | DDS 状态码 20 |
| `types/custom_types.h` | `RobotName::CM1`、`SkillBridge=20` / `kSkillBridge=20` |
| `main.cpp` | `CM1_COMMAND_INTERFACE=keyboard` / `dds` |
| `CMakeLists.txt` | skill_stack、orocos-kdl、安装规则 |
| `cm1_api/run_cm1.sh` | `--client-only` 客户端模式 |



## 回退流程与独立更新

日常运行 `run_cm1.sh` 直接启动环境和任务。源码检查、同步、桥接编译及安装统一通过独立命令执行。

```bash
python3 ~/zh2/st2/sync_cm1_skill.py
```

更新命令持有互斥锁，检查同步冲突，记录技能栈、状态机、客户端及配置输入，构建成功并核验动态库后写入安装版本记录。源码时间偏差通过干净构建处理。更新后由操作者重启桥接控制器。

桥接控制器运行时，按 z 到预备观测位，按 v 采集闭门把手并启动推理。采集时机械臂保持观测姿态，采集失败会保持并提示重试。再次按 v 中止并回预备位后，使用以下按键选择回退。回位途中输入会等回位完成。

| 按键 | 状态码 | 序列 |
|---|---|---|
| 4 | 21 | 开门、旋钮、按钮、关门 |
| 6 | 22 | 旋钮、按钮、关门 |
| 7 | 23 | 按钮、关门 |
| 8 | 24 | 关门 |

每次进入只执行一轮。重复按键不会重复提交。退出状态取消技能并通知客户端清理。客户端日志位于 `/tmp/cm1-recovery-控制器PID-状态码.log`，任务日志仍在 cm1_api/runs 中。

门参考保存在本轮唯一的 `/tmp/cm1-door-reference-*/reference.json`，包含采集关节姿态、手眼矩阵、闭门把手位姿、预测圆弧终点与采集时间。新轮推理重新采集。状态切换保留本轮参考，技能4成功时更新为该次技能生成的参考。

圆弧沿用技能4的半径 80 mm、绕工具X轴旋转90度及抓取偏置。此处记录的是现有技能轨迹的预测终点。回退关门重新检测把手，控制器按当前反馈转换到base坐标并核对，差异超过50 mm会拒绝关门，通过核对后以当前观测位置修正重新接近的终点。该阈值是本次实现默认值，实际效果需实机验收。

回退 task8 使用 closed_door_reference、open_door_reference 和 observed_open_handle。前两项为base下XYZ/RPY，最后一项为当前相机下XYZ。旧task8调用继续使用同一会话内的技能4门参考及技能7完成标志。

### 验证状态

- 用户已实机确认 ZeroState 夹爪两秒内到位及顿挫修复。全行程离线轨迹为1.963秒，速度上限0.85 rad/s、加速度上限1.5 rad/s²。
- 既有 press_button 动作补偿已由用户实机验收。
- 已通过离线Python测试的项目包括四条序列调度、失败停止后续步骤、task8参考传递、参考缺失拒绝、预测圆弧几何、无效朝向和非有限输入拒绝。
- 新门参考采集与四条回退的实机运动仍待现场验收。新视觉朝向适配的实机效果仍待确认。

离线 C++ 完整技能回归已通过，包含开门/旋钮/按钮/关门链、取消、预检和夹爪到位超时。新增参考接口、采集失败、取消、旧结果隔离及更新失败/冲突保护测试也已通过。

四个回退状态与手动SkillBridge共用一套DDS服务和执行器，防止多个状态同时回复请求。

### 本次最终构建核验（2026-12-02）

桥接控制器、独立控制器均完成干净构建和安装，动态库无缺失或未解析符号。独立更新命令在无变更时跳过构建。最终日志与安装产物 SHA256 保存在 `~/zh2/st2/verification/recovery_delivery_20261202/`。

可重复执行以下离线测试（不连接机械臂控制接口）：

```bash
cd ~/zh2/st2/cm1_deploy_orin-arm_new/build
export LD_LIBRARY_PATH="$PWD/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
../build-button-reference/manipulation/cm1_skill_test --recovery-interface
../build-button-reference/manipulation/cm1_skill_test --recovery-close
../build-button-reference/manipulation/cm1_skill_test
```

三项均已通过。独立关门测试覆盖工作线程重启后的参考恢复、把手偏差拒绝及请求结果标识；完整回归覆盖原有技能链。四条回退的实机接触动作仍由操作者执行验收，本次未启动实机控制器。


### 统一观察位（最新实现）

推理前把手采集与回退开门、旋钮/按钮、关门前检测，均先到原 Zero 观察位：J1–J6=[0.036884242,-1.740056695,0.221446264,-0.019594859,1.501309700,-1.564735021] rad，夹爪打开至−1.1868 rad。目标由技能参数 joint_pos_home_ 提供，桥接与独立控制器共用同步后的参数。

新增 task10 Observe 请求无目标参数，由已有控制器运动到固定观察位。客户端等待实际到位后才取新帧；各关节误差≤0.02 rad、臂速≤0.02 rad/s并持续0.2秒。夹爪另有打开稳定检查。轨迹结束后等候超过8秒未稳定则停止本轮。6、7仍使用同一观察帧，不在两者之间重新移动。task10不覆盖门参考。

按v：移动到观察位并稳定→采集门把手参考→回原ChunkControl预备位并稳定→开始推理。采集失败或取消后返回预备位，不开始推理。移动超时保持最后目标，可按v重试观察位，或按数字键选择技能；缺少门参考时会明确报告并保持。

4678：观察位检测把手→开门→观察位同帧检测旋钮/按钮→6、7→观察位重新检测把手→8。678、78和8从相应检测节点开始。每个新检测节点均先移动到观察位，数字键仍自动执行整轮。

这是新修改的运动路径，实机尚未验收。日常启动不编译；修改后通过独立更新命令构建安装，并由操作者重启控制器加载新版。

统一观察位改动已完成两套控制器构建安装；观察位目标、夹爪打开、反馈冻结超时拒绝、客户端移动失败停止取图、独立关门及完整技能离线回归通过。动态库与无变更更新检查通过。验证记录：`~/zh2/st2/verification/observation_delivery_20261202/`。本次未执行实机运动，需重启控制器加载新版后由操作者验收新增观察位路径。

### v停止推理与数字键接管（超时处理修正）

推理中按v：关闭推理会话并停止动作下发→回预备位→按数字键自动进入剩余技能。回位途中可按4/6/7/8预选，以最后一次选择为准；完成当前运动后自动接管。推理还运行时直接选数字键会提示先按v，不执行技能。

观察位或回位超时进入失败持位阶段，保持最后目标并打印goal、actual、error、velocity和未稳定关节。该阶段数字键可进入技能状态，由技能从实际反馈重新规划观察位；v则重新尝试观察位采集。缺少本轮门参考时，6/7/8明确报告，不启动技能。d/x/r退出仍可用。

稳定判据：J1–J6位置误差≤0.02 rad、速度≤0.02 rad/s；J7开爪反馈≤−1.1 rad、速度≤0.05 rad/s，连续0.2秒。轨迹结束后最多等8秒。观察位与回位期间夹爪使用Kp=8、Kd=0.3；正常推理的软保持参数不变。当前超时原因尚无现场逐关节数据确认，需用新诊断日志复测，不能将缺陷修复视为实机到位已验收。

现场记录：按 z 后 J7 开爪命令为 −1.1868 rad，实际稳定在 −1.1421 rad。现场确认该开口满足任务。开爪到位以 J7 反馈不高于 −1.1 rad 为准，仍检查速度和稳定时间。此记录用于软件验收，目标角度仍为 −1.1868 rad。
