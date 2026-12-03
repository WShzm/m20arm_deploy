# VLA 仿真

模拟服务端沿用正式 WebSocket 和 msgpack-numpy 格式，接收观测并返回六关节摆动轨迹，用于验证通信与执行链路，不运行真实 VLA 模型。

## 构建客户端

在工程根目录执行：

```bash
mkdir -p build_sim && cd build_sim
cmake .. -DBUILD_SIM=ON
make -j4
```

## 启动

在工程根目录启动模拟服务端：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
python3 -m pip install numpy msgpack websockets tomli
python3 tests/mock_chunk_server.py
```

确认 `config/config.toml` 中 `host = "127.0.0.1"`，另开终端从工程根目录执行：

```bash
./build_sim/m20arm_deploy
```

按 `z`，等待 `prepare motion done` 后按 `v`。再次按 `v` 停止并回位，两次按键间隔超过 1.5 秒。当前默认 120 秒自动结束，回位后保持准备姿态。服务端按 Ctrl+C 退出。

## 常用参数

| 参数 | 作用 |
|---|---|
| `--amplitude 0.35` | 增大摆动幅度，默认 0.25 rad，最大 0.4 rad |
| `--delay-ms 300` | 模拟推理耗时，默认 200 ms |
| `--no-images` | 使用外部相机话题，关闭内置三路测试图像 |
| `--image-stale-s 0` | 关闭像素冻结检查，适用于真实相机静止画面 |
| `--config 路径` | 指定 TOML；运行安装包时应与客户端使用同一份配置 |

默认测试图像为三路 640×480、30 Hz。缺图、格式错误或像素持续冻结时不返回新动作；已有 chunk 仍会继续消费。动作采样与最大请求频率均为 15 Hz，同时只允许一个请求在途。
