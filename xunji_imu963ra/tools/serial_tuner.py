# -*- coding: utf-8 -*-
"""
MSPM0 小车串口调参工具
用法:
  监听采集:  python tools/serial_tuner.py listen --port COM5 --seconds 8 --name test1
  发送指令:  python tools/serial_tuner.py send --port COM5 --cmd "slider,AngleKp,0.8"
  连通测试:  python tools/serial_tuner.py ping --port COM5
运动类指令(anglewalk/forward等)需加 --i-know-car-will-move 确认。
"""
import argparse
import sys
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAP_DIR = ROOT / "captures"

BAUD = 115200
MOTION_KEYS = ("button,",)


def open_port(port: str) -> serial.Serial:
    ser = serial.Serial(port, BAUD, timeout=0.1)
    ser.reset_input_buffer()
    return ser


def cmd_send(args):
    if any(k in args.cmd for k in MOTION_KEYS) and not args.i_know_car_will_move:
        print("[拒绝] 该指令会让小车动作，请加 --i-know-car-will-move 确认")
        sys.exit(2)
    with open_port(args.port) as ser:
        for _ in range(2):  # 蓝牙首包易丢，重复发两次（指令幂等）
            ser.write((args.cmd + "\r\n").encode("ascii"))
            time.sleep(0.4)
        print(f"[已发送 x2] {args.cmd}")
        time.sleep(0.3)
        while ser.in_waiting:
            line = ser.readline().decode("ascii", "replace").strip()
            if line:
                print(f"[回显] {line}")


def cmd_ping(args):
    print(f"监听 {args.port} @ {BAUD}，5 秒...")
    n_data = 0
    with open_port(args.port) as ser:
        t0 = time.time()
        while time.time() - t0 < 5.0:
            line = ser.readline().decode("ascii", "replace").strip()
            if not line:
                continue
            parts = line.split(",")
            tag = "数据" if len(parts) == 5 else "日志"
            if len(parts) == 5:
                n_data += 1
            print(f"[{tag}] {line}")
    if n_data:
        print(f"\n[OK] 收到 {n_data} 帧 5 通道数据，链路正常")
    else:
        print("\n[警告] 5 秒内没有收到 5 通道数据帧，检查 COM 口/波特率/板子是否上电")


def cmd_listen(args):
    CAP_DIR.mkdir(exist_ok=True)
    csv_path = CAP_DIR / f"{args.name}.csv"
    rows = []
    logs = []
    print(f"采集 {args.seconds}s @ {args.port} ...")
    with open_port(args.port) as ser:
        # 静置后排空在途 stale 数据，避免上一轮的残留帧混入
        time.sleep(0.6)
        ser.reset_input_buffer()
        if args.cmd:
            if any(k in args.cmd for k in MOTION_KEYS) and not args.i_know_car_will_move:
                print("[拒绝] 运动指令需 --i-know-car-will-move")
                sys.exit(2)
            ser.write((args.cmd + "\r\n").encode("ascii"))
            print(f"[已发送] {args.cmd}")
        t0 = time.time()
        # track 是切换指令，补发会来回切换，禁止补发
        is_toggle = args.cmd and "track" in args.cmd
        resend_times = [] if is_toggle else [1.2, 2.4]   # 运动指令若未生效，自动补发
        activated = args.cmd is None or is_toggle
        while time.time() - t0 < args.seconds:
            line = ser.readline().decode("ascii", "replace").strip()
            if not line:
                continue
            ts = time.time() - t0
            parts = line.split(",")
            if len(parts) >= 5:   # 兼容 5/9 通道，取前5个字段
                try:
                    vals = [float(x) for x in parts[:5]]
                    rows.append((ts, *vals))
                    if any(abs(v) > 0.05 for v in vals[:4]):
                        activated = True
                except ValueError:
                    logs.append((ts, line))
            else:
                logs.append((ts, line))
            if not activated and resend_times and ts >= resend_times[0]:
                resend_times.pop(0)
                ser.write((args.cmd + "\r\n").encode("ascii"))
                print(f"[补发 {ts:.1f}s] {args.cmd}")

        # 运动指令结束后自动发送对应停止指令（button,xxx,1 -> button,xxx,0），连发3次防丢
        if args.cmd and args.cmd.startswith("button,") and args.cmd.endswith(",1"):
            stop_cmd = args.cmd[:-2] + ",0"
            for _ in range(3):
                ser.write((stop_cmd + "\r\n").encode("ascii"))
                time.sleep(0.2)
            print(f"[自动停车 x3] {stop_cmd}")

    with open(csv_path, "w", encoding="utf-8") as f:
        f.write("t,tgt_l,tgt_r,spd_l,spd_r,yaw\n")
        for r in rows:
            f.write(",".join(f"{v:.3f}" for v in r) + "\n")
    print(f"[保存] {csv_path}  共 {len(rows)} 帧数据, {len(logs)} 行日志")
    for ts, line in logs[:10]:
        print(f"  [日志 {ts:.1f}s] {line}")

    if rows:
        png_path = CAP_DIR / f"{args.name}.png"
        plot(csv_path, png_path, args.name)
        print(f"[图表] {png_path}")


def plot(csv_path: Path, png_path: Path, title: str):
    import sys as _sys
    _sys.path.insert(0, str(Path(_sys.executable).parent.parent.parent))
    from daimon_runtime import setup_plot
    setup_plot()
    import matplotlib.pyplot as plt
    import numpy as np

    data = np.genfromtxt(csv_path, delimiter=",", names=True)
    t = data["t"]
    # 航向角解卷绕：359.5 -> 0.2 的跳变还原为连续角度
    yaw = np.rad2deg(np.unwrap(np.deg2rad(data["yaw"])))
    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)

    ax = axes[0]
    ax.plot(t, data["tgt_l"], "b--", alpha=0.6, label="目标速L")
    ax.plot(t, data["tgt_r"], "r--", alpha=0.6, label="目标速R")
    ax.plot(t, data["spd_l"], "b", label="实测速L")
    ax.plot(t, data["spd_r"], "r", label="实测速R")
    ax.set_ylabel("速度 (脉冲/20ms)")
    ax.legend(loc="upper right", ncol=2)
    ax.grid(alpha=0.3)
    ax.set_title(title)

    ax = axes[1]
    ax.plot(t, yaw, "g", label="航向角(解卷绕)")
    ax.set_ylabel("Yaw (°)")
    ax.set_xlabel("时间 (s)")
    ax.legend(loc="upper right")
    ax.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(png_path, bbox_inches="tight", dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="action", required=True)

    parsers = {}
    for name in ("listen", "send", "ping"):
        parsers[name] = sub.add_parser(name)
        parsers[name].add_argument("--port", required=True)
        parsers[name].add_argument("--i-know-car-will-move", action="store_true")

    parsers["listen"].add_argument("--seconds", type=float, default=8.0)
    parsers["listen"].add_argument("--name", default="capture")
    parsers["listen"].add_argument("--cmd", default=None, help="采集开始时发送的指令")

    parsers["send"].add_argument("--cmd", required=True)

    args = ap.parse_args()
    if args.action == "send":
        cmd_send(args)
    elif args.action == "ping":
        cmd_ping(args)
    else:
        cmd_listen(args)


if __name__ == "__main__":
    main()
