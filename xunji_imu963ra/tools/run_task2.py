# -*- coding: utf-8 -*-
"""
任务2全程数据采集：远程启动H题任务，跑到 DONE/LOST 自动收尾
用法:
  python tools/run_task2.py --port COM23 --name task2_run1
说明:
  hgo 是启动/急停切换键：脚本发一次后若3秒内车没动，自动补发一次
  （第一次可能只是把 DONE/LOST 清回待机）。
  任务自然结束后（连续8秒目标速度为0）自动停止采集。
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
    ap.add_argument("--name", default="task2_run")
    ap.add_argument("--max-seconds", type=float, default=80.0)
    args = ap.parse_args()

    CAP_DIR.mkdir(exist_ok=True)
    csv_path = CAP_DIR / f"{args.name}.csv"
    png_path = CAP_DIR / f"{args.name}.png"

    rows = []
    logs = []

    def readline(ser):
        return ser.readline().decode("ascii", "replace").strip()

    with serial.Serial(args.port, BAUD, timeout=0.1) as ser:
        ser.reset_input_buffer()

        started = False
        for attempt in (1, 2):
            print(f"[*] 发送 button,hgo,1 （第{attempt}次，单次发送：hgo是切换键，重发会急停）")
            ser.write(("button,hgo,1\r\n").encode("ascii"))
            t_wait = time.time()
            while time.time() - t_wait < 3.5:
                line = readline(ser)
                if not line:
                    continue
                parts = line.split(",")
                if len(parts) >= 5:
                    try:
                        vals = [float(x) for x in parts[:5]]
                        # 诊断固件追加: 第6列=灰度位掩码, 第7列=状态机编号
                        extra = [float(x) for x in parts[5:7]] if len(parts) >= 7 else []
                        rows.append((time.time(), *vals, *extra))
                        if abs(vals[0]) > 0.05 or abs(vals[1]) > 0.05:
                            started = True
                            break
                    except ValueError:
                        pass
            if started:
                print("[*] 车已启动，开始全程采集...")
                break
            print("[!] 3.5秒未动（可能刚才只是清回待机），补发一次")

        if not started:
            print("[错误] 两次 hgo 后车仍未启动，请检查车是否在H题待机状态且选题为2")
            return

        t0 = time.time()
        zero_since = None
        while time.time() - t0 < args.max_seconds:
            line = readline(ser)
            if not line:
                continue
            ts = time.time() - t0
            parts = line.split(",")
            if len(parts) >= 5:
                try:
                    vals = [float(x) for x in parts[:5]]
                    extra = [float(x) for x in parts[5:7]] if len(parts) >= 7 else []
                    rows.append((time.time(), *vals, *extra))
                    if abs(vals[0]) > 0.05 or abs(vals[1]) > 0.05:
                        zero_since = None
                    else:
                        if zero_since is None:
                            zero_since = ts
                        elif ts - zero_since > 8.0:
                            print(f"[*] 连续8秒目标速度为0，任务已结束（t={ts:.1f}s）")
                            break
                except ValueError:
                    logs.append((ts, line))
            else:
                logs.append((ts, line))

    # 时间基准统一：以首帧为0
    if rows:
        t_base = rows[0][0]
        rows = [(r[0] - t_base, *r[1:]) for r in rows]

    n_cols = max(len(r) for r in rows)
    has_diag = n_cols >= 8
    header = "t,tgt_l,tgt_r,spd_l,spd_r,yaw,mask,state" if has_diag else "t,tgt_l,tgt_r,spd_l,spd_r,yaw"
    with open(csv_path, "w", encoding="utf-8") as f:
        f.write(header + "\n")
        for r in rows:
            f.write(",".join(f"{v:.3f}" for v in r) + "\n")
    print(f"[保存] {csv_path}  共 {len(rows)} 帧, 日志 {len(logs)} 行")
    for ts, line in logs[:10]:
        print(f"  [日志 {ts:.1f}s] {line}")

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

        n_rows = 3 if has_diag else 2
        fig, axes = plt.subplots(n_rows, 1, figsize=(13, 4 + 2 * n_rows), sharex=True)
        ax = axes[0]
        ax.plot(t, data["tgt_l"], "b--", alpha=0.6, label="目标速L")
        ax.plot(t, data["tgt_r"], "r--", alpha=0.6, label="目标速R")
        ax.plot(t, data["spd_l"], "b", label="实测速L")
        ax.plot(t, data["spd_r"], "r", label="实测速R")
        ax.set_ylabel("速度 (脉冲/20ms)")
        ax.legend(loc="upper right", ncol=2)
        ax.grid(alpha=0.3)
        ax.set_title(f"{args.name} 任务2全程")

        ax = axes[1]
        ax.plot(t, yaw, "g", label="航向角(解卷绕)")
        ax.set_ylabel("Yaw (°)")
        ax.legend(loc="upper right")
        ax.grid(alpha=0.3)

        if has_diag:
            ax = axes[2]
            ax.plot(t, data["mask"], "m", drawstyle="steps-post", label="灰度掩码(0-255)")
            ax.plot(t, data["state"] * 10, "k", drawstyle="steps-post", alpha=0.5,
                    label="状态×10 (1=TRN 2=BLD 3=ARC 4=SEEK 5=DONE 6=ERR)")
            ax.set_ylabel("诊断")
            ax.set_xlabel("时间 (s)")
            ax.legend(loc="upper right")
            ax.grid(alpha=0.3)

        fig.tight_layout()
        fig.savefig(png_path, bbox_inches="tight", dpi=110)
        plt.close(fig)
        print(f"[图表] {png_path}")


if __name__ == "__main__":
    main()
