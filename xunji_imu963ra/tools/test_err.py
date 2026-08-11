# -*- coding: utf-8 -*-
"""
大初始误差直走纠偏测试：anglewalk 起步后立即覆盖角度环增益
用法:
  python tools/test_err.py --port COM23 --kp 1.0 --kd 1.0 --name err20_kp10_kd10
流程:
  1. 手动把车头摆偏约20°
  2. 运行脚本：发 anglewalk(锁0°) → 立即发 slider 覆盖 AngleKp/AngleKd
  3. 采集5秒，自动停车，输出CSV+PNG
"""
import argparse
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAP_DIR = ROOT / "captures"
BAUD = 115200


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--kp", type=float, required=True)
    ap.add_argument("--kd", type=float, required=True)
    ap.add_argument("--name", required=True)
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()

    CAP_DIR.mkdir(exist_ok=True)
    csv_path = CAP_DIR / f"{args.name}.csv"
    png_path = CAP_DIR / f"{args.name}.png"

    rows = []
    with serial.Serial(args.port, BAUD, timeout=0.1) as ser:
        ser.reset_input_buffer()

        def send(cmd, n=2):
            for _ in range(n):
                ser.write((cmd + "\r\n").encode("ascii"))
                time.sleep(0.1)

        # anglewalk 会重置增益为 1.0/0.2，必须先发它再发 slider 覆盖
        send("button,anglewalk,1")
        send(f"slider,AngleKp,{args.kp:.3f}", n=3)
        send(f"slider,AngleKd,{args.kd:.3f}", n=3)
        print(f"[*] 已启动 anglewalk，增益覆盖为 Kp={args.kp} Kd={args.kd}，采集 {args.seconds}s ...")

        t0 = time.time()
        while time.time() - t0 < args.seconds:
            line = ser.readline().decode("ascii", "replace").strip()
            if not line:
                continue
            ts = time.time() - t0
            parts = line.split(",")
            if len(parts) >= 5:
                try:
                    vals = [float(x) for x in parts[:5]]
                    rows.append((ts, *vals))
                except ValueError:
                    pass

        for _ in range(3):
            ser.write(("button,anglewalk,0\r\n").encode("ascii"))
            time.sleep(0.2)
        print("[*] 已停车")

    with open(csv_path, "w", encoding="utf-8") as f:
        f.write("t,tgt_l,tgt_r,spd_l,spd_r,yaw\n")
        for r in rows:
            f.write(",".join(f"{v:.3f}" for v in r) + "\n")
    print(f"[保存] {csv_path}  共 {len(rows)} 帧")

    if rows:
        import sys as _sys
        _sys.path.insert(0, str(Path(_sys.executable).parent.parent.parent))
        from daimon_runtime import setup_plot
        setup_plot()
        import matplotlib.pyplot as plt
        import numpy as np

        data = np.genfromtxt(csv_path, delimiter=",", names=True)
        t = data["t"]
        yaw = np.rad2deg(np.unwrap(np.deg2rad(data["yaw"])))
        yaw_err = yaw - 0.0  # 目标0°

        # 指标：过冲次数(过0计数)、最大过冲、收敛时间(进入±2°且不离开)
        crossings = int(np.sum(np.diff(np.sign(yaw_err)) != 0))
        settle_idx = len(yaw_err) - 1
        for i in range(len(yaw_err)):
            if np.all(np.abs(yaw_err[i:]) <= 2.0):
                settle_idx = i
                break
        overshoot = float(np.max(np.abs(yaw_err[np.argmax(np.abs(yaw_err)):])) ) if len(yaw_err) else 0
        print(f"[指标] 初始误差={yaw_err[0]:.1f}° 过0次数={crossings} "
              f"收敛时间={t[settle_idx]:.2f}s 末段误差={yaw_err[-1]:.2f}°")

        fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
        ax = axes[0]
        ax.plot(t, data["tgt_l"], "b--", alpha=0.6, label="目标速L")
        ax.plot(t, data["tgt_r"], "r--", alpha=0.6, label="目标速R")
        ax.plot(t, data["spd_l"], "b", label="实测速L")
        ax.plot(t, data["spd_r"], "r", label="实测速R")
        ax.set_ylabel("速度 (脉冲/20ms)")
        ax.legend(loc="upper right", ncol=2)
        ax.grid(alpha=0.3)
        ax.set_title(f"{args.name} | Kp={args.kp} Kd={args.kd} | 过0={crossings}次 收敛={t[settle_idx]:.2f}s")

        ax = axes[1]
        ax.plot(t, yaw_err, "g", label="航向误差(°)")
        ax.axhline(0, color="k", linestyle="--", alpha=0.3)
        ax.axhline(2, color="gray", linestyle=":", alpha=0.5)
        ax.axhline(-2, color="gray", linestyle=":", alpha=0.5)
        ax.set_ylabel("Yaw 误差 (°)")
        ax.set_xlabel("时间 (s)")
        ax.legend(loc="upper right")
        ax.grid(alpha=0.3)

        fig.tight_layout()
        fig.savefig(png_path, bbox_inches="tight", dpi=110)
        plt.close(fig)
        print(f"[图表] {png_path}")


if __name__ == "__main__":
    main()
