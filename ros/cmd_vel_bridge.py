#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cmd_vel_bridge.py — ROS <-> ESP32 小车控制桥接（上位机侧）
=========================================================
把 geometry_msgs/Twist 的 /cmd_vel 转发到 ESP32 的 UDP :9090，
三种运行模式自动选择：

  1) ROS 2 (rclpy 可用)  : 订阅 /cmd_vel
  2) ROS 1 (rospy 可用)  : 订阅 /cmd_vel
  3) 无 ROS              : --demo / --once 直接发 UDP，用于方向自检

【为什么要持续发】ESP32 固件有「350ms 收不到指令立即停车」的看门狗，
所以本脚本无论 ROS 有没有新消息，都按 --rate(默认 20Hz) 重发最后一个
twist；Ctrl+C 退出前会补发一条 {0,0} 让小车立刻停下。

【方向约定 / 自检表】REP-103：linear.x 前进为正，angular.z 左转为正
  ┌────────────┬──────────────┬────────────────┬───────────────────────┐
  │ 期望动作   │ linear.x     │ angular.z      │ 实车应有的左右轮       │
  ├────────────┼──────────────┼────────────────┼───────────────────────┤
  │ 前进       │ +0.20        │  0.00          │ L=+v  R=+v            │
  │ 后退       │ -0.20        │  0.00          │ L=-v  R=-v            │
  │ 原地左转   │  0.00        │ +1.00          │ L=-v  R=+v            │
  │ 原地右转   │  0.00        │ -1.00          │ L=+v  R=-v            │
  │ 左前弧线   │ +0.20        │ +0.50          │ L<R（都向前）         │
  │ 右前弧线   │ +0.20        │ -0.50          │ L>R（都向前）         │
  └────────────┴──────────────┴────────────────┴───────────────────────┘
  若出现「发前进却右转、发右转却前进」，是物理右轮极性反了：
  在网页控制台「方向校准」里打开「右轮反相」（固件默认已开），
  或改 config.h 的 MOTOR_RIGHT_INVERT=1。

【ROS 端发送信息的格式（本脚本 = 发布端 / 转发端）】
  ROS 侧标准消息：geometry_msgs/Twist，话题 /cmd_vel
      linear.x   线速度  m/s，前进为正
      angular.z  角速度  rad/s，左转为正（REP-103）
      linear.y/z、angular.x/y 对差速底盘忽略，必须为 0
  ROS2 等价发布命令：
      ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"
  ROS1 等价发布命令：
      rostopic pub -r 20 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}'
  本脚本把订阅到的 Twist 转成 UDP JSON 发给 ESP32（UDP :9090，20Hz）：
      --format flat   : {"linear":0.2,"angular":0.5}                       默认
      --format nested : {"linear":{"x":0.2,"y":0,"z":0},"angular":{...}}    模拟 rosbridge
  固件两种格式都能解析，完整协议见 main/ros_if.h 头部。
  注意固件是零阶保持 + 350ms 失联急停，所以 ROS 没有新消息时也必须持续重发。

用法：
  python cmd_vel_bridge.py --ip 192.168.4.1              # 有 ROS 就自动订阅
  python cmd_vel_bridge.py --ip 192.168.4.1 --demo       # 无 ROS，跑方向自检
  python cmd_vel_bridge.py --ip 192.168.4.1 --once 0.2 0 # 只发一条（注意会立刻急停）
"""

import argparse
import json
import socket
import sys
import threading
import time

_stop = threading.Event()
_latest = {"linear": 0.0, "angular": 0.0}
_latest_lock = threading.Lock()


def update(linear, angular):
    with _latest_lock:
        _latest["linear"] = float(linear)
        _latest["angular"] = float(angular)


def get():
    with _latest_lock:
        return _latest["linear"], _latest["angular"]


def send_twist(sock, addr, linear, angular, fmt="flat"):
    """一条 UDP JSON Twist 报文，等价固件 GET /cmd_vel?linear=..&angular=..

    flat   : 扁平格式，最省带宽，桥接脚本默认
    nested : 标准 geometry_msgs/Twist 序列化形态，用于验证 rosbridge 直连
    """
    if fmt == "nested":
        msg = {
            "linear": {"x": float(linear), "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": float(angular)},
        }
    else:
        msg = {"linear": float(linear), "angular": float(angular)}
    payload = json.dumps(msg, separators=(",", ":"))
    sock.sendto(payload.encode("utf-8"), addr)


def heartbeat(sock, addr, rate, verbose, fmt="flat"):
    """固定频率重发最新 twist，维持固件看门狗；退出前补发 0,0。"""
    period = 1.0 / max(1, rate)
    n = 0
    while not _stop.is_set():
        lin, ang = get()
        try:
            send_twist(sock, addr, lin, ang, fmt)
        except OSError as e:
            print("[bridge] UDP 发送失败: %s" % e, file=sys.stderr)
        n += 1
        if verbose and n % rate == 0:
            print("[bridge] 1s 心跳 linear=%+.2f angular=%+.2f -> %s:%d"
                  % (lin, ang, addr[0], addr[1]))
        _stop.wait(period)
    # 退出：主动停车，不依赖失联超时
    send_twist(sock, addr, 0.0, 0.0, fmt)
    print("[bridge] 已发送停车指令 (0,0)")


def run_ros2():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist

    rclpy.init()

    class Bridge(Node):
        def __init__(self):
            super().__init__("esp32_cmd_vel_bridge")
            self.create_subscription(Twist, "/cmd_vel", self.cb, 10)
            self.get_logger().info("订阅 /cmd_vel，转发到 ESP32 UDP")

        def cb(self, msg):
            update(msg.linear.x, msg.angular.z)

    node = Bridge()
    try:
        while not _stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def run_ros1():
    import rospy
    from geometry_msgs.msg import Twist

    rospy.init_node("esp32_cmd_vel_bridge", anonymous=True)
    rospy.Subscriber("/cmd_vel", Twist,
                     lambda m: update(m.linear.x, m.angular.z))
    rospy.loginfo("订阅 /cmd_vel，转发到 ESP32 UDP")
    while not rospy.is_shutdown() and not _stop.is_set():
        rospy.sleep(0.05)


def run_demo(rate):
    """无 ROS 环境下的方向自检：按上表依次发 5 条指令，每条 1.5s。"""
    seq = [
        ("前进",     0.20,  0.00),
        ("原地左转", 0.00,  1.00),
        ("原地右转", 0.00, -1.00),
        ("右前弧线", 0.20, -0.50),
        ("后退",    -0.20,  0.00),
    ]
    print("[demo] 开始方向自检，每条 1.5s；观察实车动作是否与名称一致")
    for name, lin, ang in seq:
        print("[demo] %-8s linear=%+.2f angular=%+.2f" % (name, lin, ang))
        update(lin, ang)
        _stop.wait(1.5)
    update(0.0, 0.0)
    print("[demo] 自检结束，车辆应停止")
    _stop.wait(0.5)


def detect_ros():
    try:
        import rclpy  # noqa: F401
        return "ros2"
    except ImportError:
        pass
    try:
        import rospy  # noqa: F401
        return "ros1"
    except ImportError:
        return "none"


def main():
    ap = argparse.ArgumentParser(description="ROS /cmd_vel -> ESP32 UDP 桥接")
    ap.add_argument("--ip", default="192.168.4.1", help="ESP32 的 IP（AP 模式为 192.168.4.1）")
    ap.add_argument("--port", type=int, default=9090, help="ESP32 UDP 端口")
    ap.add_argument("--rate", type=int, default=20, help="心跳频率 Hz，需 >3Hz 才不会触发失联急停")
    ap.add_argument("--format", choices=["flat", "nested"], default="flat",
                    help="UDP 报文格式：flat=扁平 JSON（默认）；nested=标准 Twist 嵌套 JSON")
    ap.add_argument("--mode", choices=["auto", "ros2", "ros1", "none"], default="auto")
    ap.add_argument("--demo", action="store_true", help="无 ROS 时跑方向自检序列")
    ap.add_argument("--once", nargs=2, type=float, metavar=("LINEAR", "ANGULAR"),
                    help="只发一条指令后立刻停车（调试用）")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    addr = (args.ip, args.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    mode = detect_ros() if args.mode == "auto" else args.mode

    if args.once is not None:
        update(args.once[0], args.once[1])
        send_twist(sock, addr, *get(), fmt=args.format)
        print("[once] 已发送 linear=%+.2f angular=%+.2f；350ms 后固件会自动停车" % get())
        time.sleep(0.2)
        send_twist(sock, addr, 0.0, 0.0, args.format)
        return

    print("[bridge] 目标 %s:%d  心跳 %dHz  ROS 模式=%s  报文=%s"
          % (addr[0], addr[1], args.rate, mode, args.format))
    print("[bridge] 方向约定：linear.x 前进为正，angular.z 左转为正（REP-103）")

    hb = threading.Thread(target=heartbeat,
                          args=(sock, addr, args.rate, args.verbose, args.format),
                          daemon=True)
    hb.start()

    try:
        if args.demo or mode == "none":
            if not args.demo:
                print("[bridge] 未检测到 ROS；用 --demo 跑自检，或用 --once V W 发单条")
                print("[bridge] 心跳仍在发送 (0,0)，按 Ctrl+C 退出")
                while not _stop.is_set():
                    _stop.wait(0.2)
            else:
                run_demo(args.rate)
        elif mode == "ros2":
            run_ros2()
        else:
            run_ros1()
    except KeyboardInterrupt:
        pass
    finally:
        _stop.set()
        hb.join(timeout=2.0)
        sock.close()
        print("[bridge] 已退出")


if __name__ == "__main__":
    main()
