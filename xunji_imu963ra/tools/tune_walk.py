# -*- coding: utf-8 -*-
"""
walk 直走航向保持测试脚本
用法:
  python tools/tune_walk.py --port COM23 --speed 30 [--kp 7.8 --kd 0.55] [--seconds 6]
流程:
  发 slider,Speed -> button,anglewalk,1(锁定当前航向直走) -> 采集 -> button,anglewalk,0 停车
指标:
  航向最大偏差 / RMS 偏差 / 终点漂移 / 左右轮速差
注意: 小车会向前直走数秒，请确保前方空旷。
"""
import argparse
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAP_DIR = ROOT / "captures"
BAUD = 115200
COLS = 7


def open_port(port):
    ser = serial.Serial(port, BAUD, timeout=0.05)
    ser.reset_input_buffer()
    return ser


def send(ser, cmd, n=2):
    for _ in range(n):
        ser.write((cmd + "\r\n").encode("ascii"))
        time.sleep(0.25)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--speed", type=float, default=30.0)
    ap.add_argument("--kp", type=float, default=None)
    ap.add_argument("--kd", type=float, default=None)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--name", default="t")
    args = ap.parse_args()

    CAP_DIR.mkdir(exist_ok=True)
    ts = time.strftime("%H%M%S")
    fname = f"walk_{args.name}_{ts}"
    rows = []

    with open_port(args.port) as ser:
        if args.kp is not None:
            send(ser, f"slider,AngleKp,{args.kp}")
            print(f"[*] AngleKp={args.kp}")
        if args.kd is not None:
            send(ser, f"slider,AngleKd,{args.kd}")
            print(f"[*] AngleKd={args.kd}")
        send(ser, f"slider,Speed,{int(args.speed)}")
        print(f"[*] BaseSpeed={int(args.speed)}")
        time.sleep(0.2)
        ser.reset_input_buffer()
        send(ser, "button,anglewalk,1")
        print("[*] 已发送 button,anglewalk,1 —— 小车开始直走！")
        t0 = time.time()
        while time.time() - t0 < args.seconds:
            line = ser.readline().decode("ascii", "replace").strip()
            parts = line.split(",")
            if len(parts) != COLS:
                continue
            try:
                vals = [float(x) for x in parts]
            except ValueError:
                continue
            rows.append((time.time() - t0, *vals))
        send(ser, "button,anglewalk,0", n=3)
        print("[*] 已发送 button,anglewalk,0 停车")

    if len(rows) < 20:
        print(f"[!] 有效数据太少({len(rows)} 行)")
        return

    csv_path = CAP_DIR / f"{fname}.csv"
    with open(csv_path, "w", encoding="utf-8") as f:
        f.write("t,tgt_l,tgt_r,spd_l,spd_r,yaw,out_l,out_r\n")
        for r in rows:
            f.write(",".join(f"{v:.3f}" for v in r) + "\n")

    t = [r[0] for r in rows]
    yaw_raw = [r[5] for r in rows]
    # 解缠绕
    u = [yaw_raw[0]]
    for a, b in zip(yaw_raw, yaw_raw[1:]):
        d = b - a
        if d > 180.0:
            d -= 360.0
        if d < -180.0:
            d += 360.0
        u.append(u[-1] + d)

    start = sum(u[:5]) / 5.0
    dev = [y - start for y in u]
    # 起步 0.5s 后统计
    ss = [d for tt, d in zip(t, dev) if tt > 0.5]
    if not ss:
        ss = dev
    max_dev = max(abs(d) for d in ss)
    rms = (sum(d * d for d in ss) / len(ss)) ** 0.5
    drift = sum(ss[-15:]) / min(15, len(ss))
    spd_diff = sum(abs(r[3] - r[4]) for r in rows[-30:]) / min(30, len(rows))

    print(f"[结果] 样本={len(rows)}  锁定航向={start % 360:.1f}°")
    print(f"       最大偏差={max_dev:.2f}°  RMS偏差={rms:.2f}°  "
          f"终点漂移={drift:.2f}°  末段轮速差={spd_diff:.1f}")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        ax[0].plot(t, dev)
        ax[0].axhline(0, ls="--", c="r")
        ax[0].set_ylabel("yaw dev (deg)")
        ax[1].plot(t, [r[3] for r in rows], label="spd_l")
        ax[1].plot(t, [r[4] for r in rows], label="spd_r")
        ax[1].legend(); ax[1].set_xlabel("s")
        png = CAP_DIR / f"{fname}.png"
        fig.savefig(png, bbox_inches="tight")
        print(f"[*] 已保存 {csv_path.name} / {png.name}")
    except Exception as ex:
        print(f"[*] 已保存 {csv_path.name}（绘图跳过: {ex}）")


if __name__ == "__main__":
    main()
