# -*- coding: utf-8 -*-
"""
yaw90 原地转向（角度环）测试/调参脚本
用法:
  单次测试: python tools/tune_yaw90.py --port COM23
  指定参数: python tools/tune_yaw90.py --port COM23 --kp 7.8 --kd 0.55
输出:
  终端打印指标（到位时间/超调/稳态误差/振荡次数）
  captures/yaw90_*.csv 和 .png
注意: 小车会原地转 90°，请确保周围有空间。
"""
import argparse
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAP_DIR = ROOT / "captures"
BAUD = 115200
COLS = 7  # tgt_l,tgt_r,spd_l,spd_r,yaw,out_l,out_r


def norm360(a):
    while a >= 360.0:
        a -= 360.0
    while a < 0.0:
        a += 360.0
    return a


def ang_err(target, actual):
    e = target - actual
    if e > 180.0:
        e -= 360.0
    if e < -180.0:
        e += 360.0
    return e


def open_port(port):
    ser = serial.Serial(port, BAUD, timeout=0.05)
    ser.reset_input_buffer()
    return ser


def send(ser, cmd, n=2):
    for _ in range(n):  # 蓝牙首包易丢，幂等指令重复发
        ser.write((cmd + "\r\n").encode("ascii"))
        time.sleep(0.25)


def run_test(port, kp, kd, seconds, name):
    CAP_DIR.mkdir(exist_ok=True)
    ts = time.strftime("%H%M%S")
    fname = f"yaw90_{name}_{ts}"
    rows = []

    with open_port(port) as ser:
        if kp is not None:
            send(ser, f"slider,TurnKp,{kp}")
            print(f"[*] TurnKp={kp}")
        if kd is not None:
            send(ser, f"slider,TurnKd,{kd}")
            print(f"[*] TurnKd={kd}")

        # 记录起始 yaw
        time.sleep(0.3)
        ser.reset_input_buffer()
        send(ser, "button,yaw90,1", n=2)
        print("[*] 已发送 button,yaw90,1 —— 小车应开始原地转向")
        t0 = time.time()
        while time.time() - t0 < seconds:
            line = ser.readline().decode("ascii", "replace").strip()
            parts = line.split(",")
            if len(parts) != COLS:
                continue
            try:
                vals = [float(x) for x in parts]
            except ValueError:
                continue
            rows.append((time.time() - t0, *vals))

    if len(rows) < 20:
        print(f"[!] 有效数据太少({len(rows)} 行)，串口可能被占用或未通")
        return None

    csv_path = CAP_DIR / f"{fname}.csv"
    with open(csv_path, "w", encoding="utf-8") as f:
        f.write("t,tgt_l,tgt_r,spd_l,spd_r,yaw,out_l,out_r\n")
        for r in rows:
            f.write(",".join(f"{v:.3f}" for v in r) + "\n")

    t = [r[0] for r in rows]
    yaw_raw = [r[5] for r in rows]

    # 解缠绕: 把 yaw 展开成连续角度，避免 0/360 跨界污染统计
    u = [yaw_raw[0]]
    for a, b in zip(yaw_raw, yaw_raw[1:]):
        d = b - a
        if d > 180.0:
            d -= 360.0
        if d < -180.0:
            d += 360.0
        u.append(u[-1] + d)

    # 起始 yaw: 前 5 个样本均值（指令生效前的静止值）
    start_yaw = sum(u[:5]) / 5.0
    target = start_yaw + 90.0
    errs = [target - y for y in u]

    # 指标
    final_err = sum(abs(e) for e in errs[-15:]) / min(15, len(errs))
    # 超调: 转过目标的最大角度
    overshoot = max(0.0, max(-e for e in errs))
    # 到位时间: 之后 |err| 一直 < 3° 的最早时刻
    settle = None
    for i in range(len(errs)):
        if all(abs(e) < 3.0 for e in errs[i:]):
            settle = t[i]
            break
    # 振荡: 误差符号变化次数（首次越过 0 之后）
    crossings = sum(1 for a, b in zip(errs, errs[1:]) if a * b < 0)

    print(f"[结果] 样本={len(rows)}  起始yaw={norm360(start_yaw):.1f}  目标={norm360(target):.1f}")
    print(f"       到位时间={settle if settle is not None else '未到位'} s  "
          f"超调={overshoot:.1f}°  稳态误差={final_err:.2f}°  过零次数={crossings}")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        ax[0].plot(t, u, label="yaw(连续)")
        ax[0].axhline(target, ls="--", c="r", label="target")
        ax[0].legend(); ax[0].set_ylabel("deg")
        ax[1].plot(t, [r[3] for r in rows], label="spd_l")
        ax[1].plot(t, [r[4] for r in rows], label="spd_r")
        ax[1].legend(); ax[1].set_ylabel("speed"); ax[1].set_xlabel("s")
        png = CAP_DIR / f"{fname}.png"
        fig.savefig(png, bbox_inches="tight")
        print(f"[*] 已保存 {csv_path.name} / {png.name}")
    except Exception as ex:
        print(f"[*] 已保存 {csv_path.name}（绘图跳过: {ex}）")

    return dict(settle=settle, overshoot=overshoot,
                final_err=final_err, crossings=crossings)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--kp", type=float, default=None)
    ap.add_argument("--kd", type=float, default=None)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--name", default="t")
    args = ap.parse_args()
    run_test(args.port, args.kp, args.kd, args.seconds, args.name)


if __name__ == "__main__":
    main()
