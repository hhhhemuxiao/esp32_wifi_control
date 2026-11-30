#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
joystick_udp_test.py — 没有第二块 ESP32 时，用 PC 模拟摇杆发送端
================================================================
用于验证 main/remote_if.c 的接收接口，协议见 main/remote_if.h。

报文（UDP :9091，20Hz 持续发）：
    {"x":0.35,"y":0.80,"btn":0,"seq":123}
    x 横轴右为正、y 纵轴前为正、btn bit0=急停、seq 每包自增

注意固件有 350ms 失联急停 + 3 秒缓起步，所以：
  - 必须持续重发，即使数值不变；
  - 单条指令要观察完整加速过程，至少要连发 3 秒以上。

用法：
  python joystick_udp_test.py --ip 192.168.4.1 --demo
  python joystick_udp_test.py --ip 192.168.4.1 --once 0 0.8 --seconds 4
  python joystick_udp_test.py --ip 192.168.4.1            # 只发 (0,0) 心跳
"""

import argparse
import json
import socket
import time


def send(sock, addr, x, y, btn, seq):
    payload = json.dumps({"x": float(x), "y": float(y),
                          "btn": int(btn), "seq": int(seq)},
                         separators=(",", ":"))
    sock.sendto(payload.encode("utf-8"), addr)
    return payload


def emit(sock, addr, x, y, btn, seconds, rate, seq):
    """按固定频率重发同一组轴值，维持固件看门狗"""
    period = 1.0 / max(1, rate)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        send(sock, addr, x, y, btn, seq)
        seq += 1
        time.sleep(period)
    return seq


def main():
    ap = argparse.ArgumentParser(description="模拟 ESP32 摇杆发送端 -> UDP :9091")
    ap.add_argument("--ip", default="192.168.4.1", help="小车 IP（AP 模式为 192.168.4.1）")
    ap.add_argument("--port", type=int, default=9091)
    ap.add_argument("--rate", type=int, default=20, help="发送频率 Hz，需 >3Hz")
    ap.add_argument("--seconds", type=float, default=4.0,
                    help="--once 持续发送秒数，>=3.5s 才能看完 3 秒缓起步")
    ap.add_argument("--once", nargs=2, type=float, metavar=("X", "Y"),
                    help="持续发送一组固定的 x y")
    ap.add_argument("--demo", action="store_true", help="依次跑前进/右转/左转/后退自检")
    args = ap.parse_args()

    addr = (args.ip, args.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    seq = 1

    demo = [
        ("前进",     0.0,  0.8),
        ("原地右转", 0.8,  0.0),
        ("原地左转", -0.8, 0.0),
        ("后退",     0.0, -0.8),
    ]

    try:
        if args.once is not None:
            x, y = args.once
            print("[joy] 持续发送 x=%+.2f y=%+.2f 共 %.1fs" % (x, y, args.seconds))
            seq = emit(sock, addr, x, y, 0, args.seconds, args.rate, seq)
        elif args.demo:
            for name, x, y in demo:
                print("[joy] %-8s x=%+.2f y=%+.2f（3.5s，观察缓起步）" % (name, x, y))
                seq = emit(sock, addr, x, y, 0, 3.5, args.rate, seq)
        else:
            print("[joy] 只发 (0,0) 心跳，按 Ctrl+C 退出")
            while True:
                seq = emit(sock, addr, 0.0, 0.0, 0, 1.0, args.rate, seq)
    except KeyboardInterrupt:
        pass
    finally:
        # 主动停车，不依赖 350ms 失联超时
        for _ in range(3):
            send(sock, addr, 0.0, 0.0, 0, seq)
            seq += 1
            time.sleep(0.05)
        sock.close()
        print("[joy] 已补发停车指令 (0,0)，退出")


if __name__ == "__main__":
    main()
