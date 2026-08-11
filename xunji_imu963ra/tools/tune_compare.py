# -*- coding: utf-8 -*-
"""
0° vs 180° 直走PID对比测试
用法:
  python tools/tune_compare.py --port COMx
流程:
  1. 小车放在A点，航向0° → 测0°直走8秒
  2. 手动把小车转到航向180°（C点朝D点方向）→ 测180°直走8秒
  3. 生成对比图表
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


def collect_once(ser, duration: float, label: str):
    """采集一次直走数据"""
    rows = []
    t0 = time.time()
    while time.time() - t0 < duration:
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
    return rows


def analyze(rows, label):
    """分析航向稳定性"""
    if not rows:
        return None
    import numpy as np
    yaws = [r[5] for r in rows]  # yaw是第6列
    yaws = np.rad2deg(np.unwrap(np.deg2rad(np.array(yaws))))
    yaw_err = yaws - yaws[0]
    return {
        "label": label,
        "n": len(rows),
        "yaw0": yaws[0],
        "max_err": float(np.max(np.abs(yaw_err))),
        "std_err": float(np.std(yaw_err)),
        "final_err": float(yaw_err[-1]),
        "t": [r[0] for r in rows],
        "yaw_err": yaw_err.tolist(),
        "spd_l": [r[3] for r in rows],
        "spd_r": [r[4] for r in rows],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--duration", type=float, default=8.0)
    ap.add_argument("--speed", type=float, default=20.0)
    args = ap.parse_args()

    CAP_DIR.mkdir(exist_ok=True)
    ts_str = time.strftime("%H%M%S")
    png_path = CAP_DIR / f"compare_{ts_str}.png"

    results = []

    with open_port(args.port) as ser:
        # 设速度
        cmd_speed = f"slider,Speed,{int(args.speed)}"
        ser.write((cmd_speed + "\r\n").encode("ascii"))
        time.sleep(0.3)

        # ---- 测试1: 0°直走 ----
        input("\n[步骤1] 把小车放在A点，航向对准0°(朝B点方向)，按回车开始0°直走测试...")

        cmd_walk = "button,anglewalk,1"
        ser.write((cmd_walk + "\r\n").encode("ascii"))
        time.sleep(0.2)
        ser.write((cmd_walk + "\r\n").encode("ascii"))

        print(f"[*] 0°直走采集中 ({args.duration}s)...")
        rows0 = collect_once(ser, args.duration, "0°")

        # 停车
        stop_cmd = "button,anglewalk,0"
        for _ in range(3):
            ser.write((stop_cmd + "\r\n").encode("ascii"))
            time.sleep(0.2)
        print("[✓] 0°测试完成，已停车")

        r0 = analyze(rows0, "0°直走")
        results.append(r0)
        print(f"    初始航向={r0['yaw0']:.1f}° | 最大偏差={r0['max_err']:.2f}° | 标准差={r0['std_err']:.2f}°")

        # ---- 测试2: 180°直走 ----
        input("\n[步骤2] 把小车手动转到航向180°(C点朝D点方向)，按回车开始180°直走测试...")

        ser.write((cmd_walk + "\r\n").encode("ascii"))
        time.sleep(0.2)
        ser.write((cmd_walk + "\r\n").encode("ascii"))

        print(f"[*] 180°直走采集中 ({args.duration}s)...")
        rows180 = collect_once(ser, args.duration, "180°")

        # 停车
        for _ in range(3):
            ser.write((stop_cmd + "\r\n").encode("ascii"))
            time.sleep(0.2)
        print("[✓] 180°测试完成，已停车")

        r180 = analyze(rows180, "180°直走")
        results.append(r180)
        print(f"    初始航向={r180['yaw0']:.1f}° | 最大偏差={r180['max_err']:.2f}° | 标准差={r180['std_err']:.2f}°")

    # ---- 画图对比 ----
    try:
        import sys as _sys
        _sys.path.insert(0, str(Path(_sys.executable).parent.parent.parent))
        from daimon_runtime import setup_plot
        setup_plot()
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

        colors = {"0°直走": "blue", "180°直走": "red"}

        for r in results:
            label = r["label"]
            t = r["t"]
            c = colors[label]
            axes[0].plot(t, r["spd_l"], color=c, linestyle="-", alpha=0.7, label=f"{label} L")
            axes[0].plot(t, r["spd_r"], color=c, linestyle="--", alpha=0.7, label=f"{label} R")
            axes[1].plot(t, r["yaw_err"], color=c, linewidth=1.5, label=f"{label} (max={r['max_err']:.1f}°)")

        axes[0].set_ylabel("速度 (脉冲/20ms)")
        axes[0].legend(loc="upper right", fontsize=8, ncol=2)
        axes[0].grid(alpha=0.3)
        axes[0].set_title("0° vs 180° 直走PID对比")

        axes[1].axhline(0, color="k", linestyle="--", alpha=0.3)
        axes[1].set_ylabel("航向偏差 (°)")
        axes[1].set_xlabel("时间 (s)")
        axes[1].legend(loc="upper right")
        axes[1].grid(alpha=0.3)

        fig.tight_layout()
        fig.savefig(png_path, bbox_inches="tight", dpi=120)
        plt.close(fig)
        print(f"\n[✓] 对比图表: {png_path}")
    except Exception as e:
        print(f"[警告] 绘图失败: {e}")

    # 打印总结
    print("\n" + "=" * 50)
    print("[对比总结]")
    for r in results:
        status = "✓ OK" if r["max_err"] < 5.0 else "✗ 偏差大"
        print(f"  {r['label']}: 最大偏差={r['max_err']:.2f}° | 标准差={r['std_err']:.2f}° | {status}")
    print("=" * 50)
    print(f"\n[*] 请把 {png_path} 发给我分析")


if __name__ == "__main__":
    main()
