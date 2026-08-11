# -*- coding: utf-8 -*-
"""
寻迹模式(track)调参脚本 —— 基于 serial_tuner 的串口链路
用法:
  python tools/tune_track.py --port COM23 [--speed 14] [--kp 5] [--kd 15] [--seconds 8] [--name base]
流程:
  发 slider,TrackSpeed/PosKp/PosKd -> button,track,1(进入寻迹) -> 采集 -> button,track,1(退出寻迹停车)
指标:
  位置误差(LinePos-3.5) RMS/最大值 / 丢线率(LinePos<0 占比) / 平均车速 / PID输出饱和占比
注意:
  button,track 是【切换】指令, 进和出都发同一个包, 补发会来回切换, 所以只发一次并读回显确认。
  小车会真实行驶, 请先把车放到赛道上!
"""
import argparse
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAP_DIR = ROOT / "captures"
BAUD = 115200
COLS = 7
LINE_CENTER = 3.5


def open_port(port):
    ser = serial.Serial(port, BAUD, timeout=0.05)
    ser.reset_input_buffer()
    return ser


def send(ser, cmd, n=2, gap=0.25):
    """普通指令(幂等)可重复发; track 切换指令请用 send_track_toggle"""
    for _ in range(n):
        ser.write((cmd + "\r\n").encode("ascii"))
        time.sleep(gap)


def send_track_toggle(ser, expect_mode):
    """track 是切换指令: 发一次, 读回显 '->Cmd=x Mode=y' 或遥测佐证确认进入目标模式。
    expect_mode: 1=TRACK, 0=VOFA。返回是否确认成功。
    蓝牙丢包时回显可能丢, 所以同时看遥测: 进TRACK后目标速度应变非零, 退出后应全零。"""
    ser.write(b"button,track,1\r\n")
    t0 = time.time()
    while time.time() - t0 < 2.0:
        line = ser.readline().decode("ascii", "replace").strip()
        if line.startswith("->Cmd="):
            try:
                mode = int(line.rsplit("Mode=", 1)[1])
                return mode == expect_mode
            except (ValueError, IndexError):
                pass
        else:
            parts = line.split(",")
            if len(parts) == COLS:
                try:
                    vals = [float(x) for x in parts]
                    if expect_mode == 1 and (abs(vals[0]) > 0.05 or abs(vals[1]) > 0.05):
                        return True   # 遥测目标速度非零 -> 已进TRACK
                except ValueError:
                    pass
    return False


def toggle_until_confirmed(ser, expect_mode, max_try=3):
    """带补发的可靠切换: 每次发送后等待确认, 最多 max_try 次。"""
    for attempt in range(1, max_try + 1):
        ok = send_track_toggle(ser, expect_mode)
        if ok:
            return True
        print(f"[!] 第{attempt}次切换未确认, 补发...")
        time.sleep(0.3)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--speed", type=float, default=None, help="TrackSpeed")
    ap.add_argument("--kp", type=float, default=None, help="PosKp")
    ap.add_argument("--ki", type=float, default=None, help="PosKi")
    ap.add_argument("--kd", type=float, default=None, help="PosKd")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--name", default="run")
    args = ap.parse_args()

    CAP_DIR.mkdir(exist_ok=True)
    ts = time.strftime("%H%M%S")
    fname = f"track_{args.name}_{ts}"
    rows = []

    with open_port(args.port) as ser:
        if args.speed is not None:
            send(ser, f"slider,TrackSpeed,{args.speed}")
            print(f"[*] TrackSpeed={args.speed}")
        if args.kp is not None:
            send(ser, f"slider,PosKp,{args.kp}")
            print(f"[*] PosKp={args.kp}")
        if args.ki is not None:
            send(ser, f"slider,PosKi,{args.ki}")
            print(f"[*] PosKi={args.ki}")
        if args.kd is not None:
            send(ser, f"slider,PosKd,{args.kd}")
            print(f"[*] PosKd={args.kd}")
        time.sleep(0.2)
        ser.reset_input_buffer()

        ok = toggle_until_confirmed(ser, expect_mode=1)
        if not ok:
            print("[X] 多次尝试仍未确认进入寻迹, 终止本次采集(蓝牙链路太差)")
            return
        print("[*] 进入寻迹模式(已确认) —— 小车开始巡线!")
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

        ok = toggle_until_confirmed(ser, expect_mode=0)
        print(f"[*] 退出寻迹停车{'(已确认)' if ok else '(多次未确认, 请务必确认车已停!)'}")

    if len(rows) < 20:
        print(f"[!] 有效数据太少({len(rows)} 行), 检查链路")
        return

    csv_path = CAP_DIR / f"{fname}.csv"
    with open(csv_path, "w", encoding="utf-8") as f:
        f.write("t,tgt_l,tgt_r,spd_l,spd_r,linepos,out_l,out_r\n")
        for r in rows:
            f.write(",".join(f"{v:.3f}" for v in r) + "\n")

    t = [r[0] for r in rows]
    lp = [r[5] for r in rows]
    spd = [(r[3] + r[4]) / 2.0 for r in rows]

    valid = [(tt, p) for tt, p in zip(t, lp) if p >= 0]
    lost = [(tt, p) for tt, p in zip(t, lp) if p < 0]
    lost_ratio = len(lost) / len(lp) * 100.0

    if valid:
        errs = [p - LINE_CENTER for _, p in valid]
        rms = (sum(e * e for e in errs) / len(errs)) ** 0.5
        max_err = max(abs(e) for e in errs)
    else:
        rms = max_err = float("nan")

    # 起步 0.5s 后的行驶段平均速度
    run_spd = [s for tt, s in zip(t, spd) if tt > 0.5]
    mean_spd = sum(run_spd) / len(run_spd) if run_spd else 0.0
    # PID 输出饱和占比(|out|>950)
    sat = sum(1 for r in rows if abs(r[6]) > 950 or abs(r[7]) > 950) / len(rows) * 100.0

    print(f"[结果] 样本={len(rows)}  有效帧={len(valid)}  丢线率={lost_ratio:.1f}%")
    print(f"       位置误差 RMS={rms:.2f}  最大={max_err:.2f} (满量程3.5)")
    print(f"       平均车速={mean_spd:.1f}  输出饱和占比={sat:.1f}%")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        ax[0].plot([tt for tt, _ in valid], [p for _, p in valid], "g.-", ms=3, label="LinePos")
        if lost:
            ax[0].plot([tt for tt, _ in lost], [LINE_CENTER] * len(lost), "rx", ms=4, label="丢线")
        ax[0].axhline(LINE_CENTER, ls="--", c="gray")
        ax[0].set_ylabel("LinePos"); ax[0].set_ylim(-0.5, 7.5)
        ax[0].legend(loc="upper right"); ax[0].grid(alpha=0.3)
        ax[0].set_title(f"{fname}  丢线率={lost_ratio:.1f}%  RMS={rms:.2f}")
        ax[1].plot(t, [r[1] for r in rows], "b--", alpha=0.6, label="tgt_l")
        ax[1].plot(t, [r[2] for r in rows], "r--", alpha=0.6, label="tgt_r")
        ax[1].plot(t, [r[3] for r in rows], "b", label="spd_l")
        ax[1].plot(t, [r[4] for r in rows], "r", label="spd_r")
        ax[1].set_ylabel("speed"); ax[1].legend(loc="upper right", ncol=2); ax[1].grid(alpha=0.3)
        ax[2].plot(t, [r[6] for r in rows], "b", label="out_l")
        ax[2].plot(t, [r[7] for r in rows], "r", label="out_r")
        ax[2].set_ylabel("PID out"); ax[2].set_xlabel("s")
        ax[2].legend(loc="upper right"); ax[2].grid(alpha=0.3)
        png = CAP_DIR / f"{fname}.png"
        fig.tight_layout()
        fig.savefig(png, bbox_inches="tight", dpi=110)
        print(f"[*] 已保存 {csv_path.name} / {png.name}")
    except Exception as ex:
        print(f"[*] 已保存 {csv_path.name}(绘图跳过: {ex})")


if __name__ == "__main__":
    main()
