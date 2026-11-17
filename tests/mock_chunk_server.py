#!/usr/bin/env python3
"""仿真专用：正式格式的 WebSocket chunk 服务端和三路测试图像。"""

import argparse
import asyncio
import hashlib
import math
import os
from pathlib import Path
import time

import msgpack
import numpy as np
import websockets
from websockets.exceptions import ConnectionClosed


def encode_array(value):
    # 沿用 openpi_client.msgpack_numpy 的 ndarray 格式。
    if isinstance(value, np.ndarray):
        value = np.ascontiguousarray(value)
        return {b"__ndarray__": True, b"dtype": value.dtype.str,
                b"shape": value.shape, b"data": value.tobytes()}
    raise TypeError(f"不支持的类型：{type(value)}")


def decode_array(value):
    if value.get(b"__ndarray__"):
        return np.frombuffer(value[b"data"], dtype=value[b"dtype"]).reshape(value[b"shape"])
    return value


def pack(value):
    return msgpack.packb(value, default=encode_array, use_bin_type=True)


def metadata(config, action_code):
    order = [f"arm_joint_{i}" for i in range(1, 7)] + ["gripper"]
    return {
        "action_protocol": "arm_gripper_absolute_v1",
        "observation_schema": "rl_deploy_turn_knob_press_button_3cam_v1",
        "camera_mode": "triple", "atomic_action_code": action_code,
        "supported_atomic_action_codes": [action_code],
        "arm_output_representation": "absolute",
        "gripper_observation_convention": "1_open_0_closed",
        "gripper_convention": "1_open_0_closed",
        "server_action_gripper_convention": "0_open_1_closed",
        "orin_action_gripper_adapter": "invert_1_minus_x",
        "state_normalization": "quantile", "action_normalization": "quantile",
        "client_raw_state_dim": 29, "state_dim": 13,
        "action_dim": 7, "control_hz": 15, "action_horizon": 50,
        "rtc_enabled": False, "arm_gripper_state_history_steps": 0,
        "state_order": order + [f"arm_torque_{i}" for i in range(1, 7)],
        "action_order": order, "training_prompt": config["task"]["prompt"],
    }


def validate(observation):
    for key, size in (("arm_gripper", 7), ("wheel_leg_joints", 16), ("arm_torque", 6)):
        value = observation[f"observation/{key}"]
        if value.shape != (size,) or value.dtype != np.dtype("<f4") or not np.isfinite(value).all():
            raise ValueError(f"{key} 必须是有限的 float32[{size}]")
    q = observation["observation/arm_gripper"]
    if not 0 <= q[6] <= 1:
        raise ValueError("观测夹爪必须为 1 开、0 关")
    for name in ("global", "wrist", "front"):
        image = observation["images"][f"observation.images.{name}_rgb"]
        if image.shape != (224, 224, 3) or image.dtype != np.uint8:
            raise ValueError(f"{name} 必须是 uint8[224,224,3]")
    tick = observation["obs_control_tick"]
    if not isinstance(tick, int) or tick < 0 or not math.isfinite(observation["obs_timestamp"]):
        raise ValueError("无效的观测时间戳或控制步")
    return q, tick


class TestImages:
    def __init__(self, config):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from sensor_msgs.msg import Image

        self.rclpy, self.Image = rclpy, Image
        rclpy.init(args=[])
        self.node = rclpy.create_node("vla_mock_images")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.publishers = []
        self.frames = []
        for name in ("global", "wrist", "front"):
            topic = config["camera"][f"{name}_topic"]
            self.publishers.append(self.node.create_publisher(Image, topic, qos))
            print(f"测试图像 {name}: {topic}", flush=True)
        # 预生成图像，避免发布时逐帧进行大数组到 ROS 消息的转换。
        for frame in range(8):
            messages = []
            for i, name in enumerate(("global", "wrist", "front")):
                pixels = np.zeros((480, 640, 3), dtype=np.uint8)
                pixels[:, :, i] = 100
                column = frame * 78
                pixels[:, column:column + 16, :] = 255
                message = Image()
                message.header.frame_id = name
                message.height, message.width = pixels.shape[:2]
                message.encoding, message.step = "rgb8", 640 * 3
                message.data = pixels.tobytes()
                messages.append(message)
            self.frames.append(messages)

    async def run(self):
        frame = 0
        while True:
            stamp = self.node.get_clock().now().to_msg()
            for publisher, message in zip(self.publishers, self.frames[frame % len(self.frames)]):
                message.header.stamp = stamp
                # 将帧号编码进图像；缩放后仍可检查是否冻结。
                pixels = np.frombuffer(message.data, dtype=np.uint8).reshape(480, 640, 3)
                for bit in range(24):
                    pixels[200:232, bit * 24:(bit + 1) * 24] = 255 if frame & (1 << bit) else 0
                publisher.publish(message)
            self.rclpy.spin_once(self.node, timeout_sec=0)
            frame += 1
            await asyncio.sleep(1 / 30)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


async def main(args, config):
    images = None if args.no_images else TestImages(config)
    image_task = asyncio.create_task(images.run()) if images else None
    info = metadata(config, args.action_code or config["task"]["manual_action_code"])

    async def handle(connection, *_):
        base = None
        requests = 0
        fingerprints = {}
        last_changes = {}
        previous_request = None
        print("客户端已连接，新会话", flush=True)
        try:
            await connection.send(pack(info))
            while True:
                try:
                    payload = await asyncio.wait_for(connection.recv(), timeout=args.request_idle_s)
                except asyncio.TimeoutError:
                    print("未收到完整观测请求，停止本会话，不再返回动作", flush=True)
                    await connection.close(code=1000, reason="observation timeout")
                    return
                started = time.monotonic()
                observation = msgpack.unpackb(payload, object_hook=decode_array, raw=False)
                q, tick = validate(observation)
                # 正式协议没有图像帧时间戳；仿真额外用像素变化检测冻结。
                for name in ("global", "wrist", "front"):
                    image = observation["images"][f"observation.images.{name}_rgb"]
                    digest = hashlib.blake2b(image.tobytes(), digest_size=8).digest()
                    if digest != fingerprints.get(name):
                        fingerprints[name] = digest
                        last_changes[name] = started
                    elif args.image_stale_s > 0 and started - last_changes[name] > args.image_stale_s:
                        raise ValueError(f"{name} 图像像素停止更新，停止返回动作")
                if observation["prompt"] != info["training_prompt"]:
                    raise ValueError("prompt 与握手元数据不一致")
                if base is None:
                    base = q.copy()
                    print(f"起点={base.tolist()}", flush=True)
                    print("三路图像均已通过形状和类型检查", flush=True)
                actions = np.tile(base, (50, 1)).astype("<f4")
                ticks = tick + np.arange(50)
                # 六关节从初始位置连续起步，以不同幅度、周期往复。
                scales = np.array([1.0, 0.7, 0.8, 1.0, 0.6, 0.8])
                rates = np.array([1.0, 0.8, 0.6, 1.2, 0.9, 0.7])
                phase = 2 * np.pi * ticks[:, None] * rates / (15 * args.period)
                actions[:, :6] += args.amplitude * scales * np.sin(phase)
                lower = [-2.4, -3.1415, 0.0, -2.0, -1.644, -2.685]
                upper = [3.1415, 0.0, 3.1415, 2.784, 1.570, 2.754]
                actions[:, :6] = np.clip(actions[:, :6], lower, upper)
                # 正式服务端默认返回 0 开、1 关；由 C++ 执行一次反转。
                actions[:, 6] = 1 - actions[:, 6]
                await asyncio.sleep(args.delay_ms / 1000)
                await connection.send(pack({"actions": actions, "server_timing": {
                    "infer_ms": (time.monotonic() - started) * 1000}}))
                requests += 1
                means = [observation["images"][f"observation.images.{name}_rgb"].mean(axis=(0, 1)).round(1).tolist()
                         for name in ("global", "wrist", "front")]
                hz = 0 if previous_request is None else 1 / (started - previous_request)
                previous_request = started
                print(f"request={requests} tick={tick} rows=50 请求频率={hz:.2f}Hz "
                      f"关节={q[:6].round(3).tolist()} 图像RGB均值={means}", flush=True)
        except ConnectionClosed:
            pass
        except Exception as error:
            print(f"请求失败：{error}", flush=True)
            await connection.send(str(error))
            await connection.close(code=1011, reason="invalid mock observation")
        finally:
            print("会话结束", flush=True)

    try:
        async with websockets.serve(handle, args.host, args.port, compression=None, max_size=None):
            print(f"仿真专用服务端 ws://{args.host}:{args.port}，任务码 {info['atomic_action_code']}，"
                  f"六关节摆动，最大幅度 {args.amplitude} rad，基准周期 {args.period} s", flush=True)
            print(f"模拟耗时 {args.delay_ms} ms；15 Hz 是动作采样频率，实际推理频率由请求节奏决定。", flush=True)
            print("启动机械臂仿真，按 z，等待 prepare motion done 后按 v；再次按 v 停止并回位。", flush=True)
            if image_task:
                await image_task
            else:
                await asyncio.Future()
    finally:
        if image_task:
            image_task.cancel()
        if images:
            images.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[1] / "config/config.toml")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--action-code", type=int, help="默认使用 TOML 的 manual_action_code")
    parser.add_argument("--no-images", action="store_true", help="使用外部相机话题")
    parser.add_argument("--amplitude", type=float, default=0.25, help="六关节最大摆动幅度，rad")
    parser.add_argument("--period", type=float, default=8.0, help="摆动周期，秒")
    parser.add_argument("--delay-ms", type=float, default=200, help="模拟推理耗时，非服务端实测值")
    parser.add_argument("--image-stale-s", type=float, default=1.0, help="图像像素冻结阈值；0 关闭检测")
    parser.add_argument("--request-idle-s", type=float, default=5.0, help="没有观测请求时关闭会话的秒数")
    args = parser.parse_args()
    if not math.isfinite(args.period) or args.period <= 0 or not math.isfinite(args.amplitude) or not 0 <= args.amplitude <= 0.4:
        parser.error("period 必须大于 0，amplitude 必须在 [0,0.4] rad 内")
    if not math.isfinite(args.delay_ms) or args.delay_ms < 0:
        parser.error("delay-ms 必须非负")
    if not math.isfinite(args.image_stale_s) or args.image_stale_s < 0 or not math.isfinite(args.request_idle_s) or args.request_idle_s <= 0:
        parser.error("image-stale-s 必须非负，request-idle-s 必须大于 0")
    if not args.no_images and int(os.environ.get("ROS_DOMAIN_ID", "0")) != 0:
        parser.error("当前 C++ 订阅使用 domain 0，请设置 ROS_DOMAIN_ID=0")
    try:
        import tomllib
    except ImportError:
        import tomli as tomllib
    with args.config.open("rb") as stream:
        config = tomllib.load(stream)
    args.port = args.port if args.port is not None else config["client"]["port"]
    try:
        asyncio.run(main(args, config))
    except KeyboardInterrupt:
        pass
