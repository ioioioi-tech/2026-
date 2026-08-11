# -*- coding: utf-8 -*-
"""
180度直走PID调试脚本
用法:
  1. 先把小车放在场地C点附近，航向对准D点方向（约180°）
  2. 运行: python tools/tune_180.py --port COMx
  3. 脚本会自动发送 anglewalk 指令锁定180°直走，采集8秒数据
  4. 生成的 captures/tune180_*.csv 和 .png 发给我分析
"""
import argparse
import sys
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAP_DIR = ROOT / "captures"
BAUD = 115200


def open_port(port: str) -> serial.Serial:
    ser = serial.Serial(port, BAUD, timeout=0.1)
    ser.reset_input_buffer()
    return ser


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="串口号，如 COM5")
    ap.add_argument("--seconds", type=float, default=8.0, help="采集时长(秒)")
    ap.add_argument("--speed", type=float, default=20.0, help="直走基准速度")
    args = ap.parse_args()

    CAP_DIR.mkdir(exist_ok=True)

    # 先用当前时间戳命名，避免覆盖
    ts_str = time.strftime("%H%M%S")
    name = f"tune180_{ts_str}"
    csv_path = CAP_DIR / f"{name}.csv"
    png_path = CAP_DIR / f"{name}.png"

    rows = []
    logs = []

    print(f"[*] 连接 {args.port} @ {BAUD} ...")
    with open_port(args.port) as ser:
        # 发送 anglewalk 指令：锁定当前航向直走
        # 但我们需要锁定180°，所以先手动转到位再发指令
        # 或者用 slider 设好速度后再发 anglewalk
        cmd_speed = f"slider,Speed,{int(args.speed)}"
        cmd_walk = "button,anglewalk,1"

        print(f"[*] 发送: {cmd_speed}")
        ser.write((cmd_speed + "\r\n").encode("ascii"))
        time.sleep(0.3)

        print(f"[*] 发送: {cmd_walk}  (小车即将直走！)")
        ser.write((cmd_walk + "\r\n").encode("ascii"))
        time.sleep(0.3)
        # 补发一次防丢
        ser.write((cmd_walk + "\r\n").encode("ascii"))

        print(f"[*] 采集 {args.seconds}s 数据中...")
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
                    logs.append((ts, line))
            else:
                logs.append((ts, line))

        # 自动停车
        stop_cmd = "button,anglewalk,0"
        for _ in range(3):
            ser.write((stop_cmd + "\r\n").encode("ascii"))
            time.sleep(0.2)
        print(f"[*] 已发送停车指令")

    # 保存CSV
    with open(csv_path, "w", encoding="utf-8") as f:
        f.write("t,tgt_l,tgt_r,spd_l,spd_r,yaw\n")
        for r in rows:
            f.write(",".join(f"{v:.3f}" for v in r) + "\n")
    print(f"[✓] CSV 保存: {csv_path}  ({len(rows)} 帧)")

    # 画图
    if rows:
        try:
            import sys as _sys
            _sys.path.insert(0, str(Path(_sys.executable).parent.parent.parent))
            from daimon_runtime import setup_plot
            setup_plot()
            import matplotlib.pyplot as plt
            import numpy as np

            data = np.genfromtxt(csv_path, delimiter=",", names=True)
            t = data["t"]
            yaw = np.rad2deg(np.unwrap(np.deg2rad(data["yaw"])))

            # 计算关键指标
            yaw_err = yaw - yaw[0]  # 相对初始航向的偏差
            max_err = np.max(np.abs(yaw_err))
            std_err = np.std(yaw_err)

            fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)

            ax = axes[0]
            ax.plot(t, data["tgt_l"], "b--", alpha=0.6, label="目标速L")
            ax.plot(t, data["tgt_r"], "r--", alpha=0.6, label="目标速R")
            ax.plot(t, data["spd_l"], "b", label="实测速L")
            ax.plot(t, data["spd_r"], "r", label="实测速R")
            ax.set_ylabel("速度 (脉冲/20ms)")
            ax.legend(loc="upper right", ncol=2)
            ax.grid(alpha=0.3)
            ax.set_title(f"180°直走PID测试 | 最大航向偏差={max_err:.2f}° | 标准差={std_err:.2f}°")

            ax = axes[1]
            ax.plot(t, yaw_err, "g", label="航向偏差(°)")
            ax.axhline(0, color="k", linestyle="--", alpha=0.3)
            ax.set_ylabel("Yaw 偏差 (°)")
            ax.set_xlabel("时间 (s)")
            ax.legend(loc="upper right")
            ax.grid(alpha=0.3)

            fig.tight_layout()
            fig.savefig(png_path, bbox_inches="tight", dpi=110)
            plt.close(fig)
            print(f"[✓] 图表保存: {png_path}")
            print(f"\n[统计] 初始航向={yaw[0]:.1f}° | 最大偏差={max_err:.2f}° | 标准差={std_err:.2f}°")
            print(f"       偏差越小越好，一般要求 < 5° 为合格")
        except Exception as e:
            print(f"[警告] 绘图失败: {e}")

    print(f"\n[*] 请把 {csv_path} 和截图发给我分析")


if __name__ == "__main__":
    main()
