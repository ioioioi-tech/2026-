# -*- coding: utf-8 -*-
"""
速度环PID自动调参脚本
用法:
  架空调试(推荐): python tools/tune_speed.py --port COM23 --target 40 --i-know-car-will-move
  自定义时长:     python tools/tune_speed.py --port COM23 --target 40 --duration 3 --i-know-car-will-move

流程:
  1. 固定 Ki=0 扫 SpeedKp，找到不过冲/收敛最快的 Kp
  2. 固定最优 Kp 扫 SpeedKi，消除稳态误差
  3. 在最优点附近细扫一轮
  4. 输出排名与最优参数

评分指标(越小越好): 稳态误差 + 稳态波动 + 超调 + 左右轮不对称度
安全: 每组测试结束自动停车(x3)，异常中断也会尝试停车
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


def send_cmd(ser: serial.Serial, cmd: str, times: int = 2):
    for _ in range(times):
        ser.write((cmd + "\r\n").encode("ascii"))
        time.sleep(0.15)


def stop_car(ser: serial.Serial):
    send_cmd(ser, "button,forward,0", times=3)


def collect_data(ser: serial.Serial, duration: float):
    """采集数据: 返回 [(t, tgt_l, spd_l, spd_r), ...]"""
    rows = []
    t0 = time.time()
    while time.time() - t0 < duration:
        line = ser.readline().decode("ascii", "replace").strip()
        if not line:
            continue
        parts = line.split(",")
        if len(parts) >= 5:
            try:
                vals = [float(x) for x in parts[:5]]
                rows.append((time.time() - t0, vals[0], vals[2], vals[3]))
            except ValueError:
                pass
    return rows


def analyze(data, target):
    """分析阶跃响应，返回评分字典（score 越小越好）"""
    if len(data) < 20:
        return {"score": 9999, "note": "数据不足", "n": len(data)}

    import numpy as np
    arr = np.array([(d[2], d[3]) for d in data])   # spd_l, spd_r
    t = np.array([d[0] for d in data])

    n = len(data)
    ss_start = int(n * 0.6)                        # 后 40% 视为稳态
    ss = arr[ss_start:]

    metrics = {}
    for i, name in enumerate(("L", "R")):
        spd = arr[:, i]
        ss_spd = ss[:, i]
        ss_err = target - ss_spd
        metrics[f"ss_err_{name}"] = float(np.mean(ss_err))      # 稳态误差(带符号)
        metrics[f"ss_std_{name}"] = float(np.std(ss_spd))       # 稳态波动
        overshoot = float(np.max(spd) - target) if target > 0 else 0.0
        metrics[f"ov_{name}"] = max(0.0, overshoot)             # 超调量
        # 上升时间 10% -> 90%
        try:
            t10 = t[np.argmax(spd >= 0.1 * target)]
            t90 = t[np.argmax(spd >= 0.9 * target)]
            metrics[f"tr_{name}"] = float(t90 - t10)
        except Exception:
            metrics[f"tr_{name}"] = 9.9

    # 左右不对称度（稳态段两轮速度差）
    asym = float(np.mean(np.abs(ss[:, 0] - ss[:, 1])))

    abs_err = (abs(metrics["ss_err_L"]) + abs(metrics["ss_err_R"])) / 2
    std = (metrics["ss_std_L"] + metrics["ss_std_R"]) / 2
    ov = (metrics["ov_L"] + metrics["ov_R"]) / 2
    tr = (metrics["tr_L"] + metrics["tr_R"]) / 2

    score = abs_err * 3.0 + std * 1.0 + ov * 0.5 + asym * 1.5 + tr * 2.0

    metrics.update({"score": score, "asym": asym, "abs_err": abs_err,
                    "ov": ov, "tr": tr, "n": n})
    return metrics


def run_test(ser, kp, ki, target, duration):
    print(f"\n  → Kp={kp:.3f} Ki={ki:.3f} ...", end=" ", flush=True)
    send_cmd(ser, f"slider,SpeedKp,{kp:.3f}")
    time.sleep(0.05)
    send_cmd(ser, f"slider,SpeedKi,{ki:.3f}")
    time.sleep(0.05)
    send_cmd(ser, f"slider,Speed,{target}")
    time.sleep(0.2)

    send_cmd(ser, "button,forward,1")
    data = collect_data(ser, duration)
    stop_car(ser)
    time.sleep(0.8)   # 等积分/惯性平息

    r = analyze(data, target)
    r.update({"kp": kp, "ki": ki, "data": data})
    if "note" in r:
        print(f"score=9999 ({r['note']})")
    else:
        print(f"score={r['score']:.2f} (稳态误差={r['abs_err']:.1f} 波动={r['ov']:.1f}超调 "
              f"不对称={r['asym']:.1f} 上升={r['tr']*1000:.0f}ms)")
    return r


def print_ranking(results):
    ok = [r for r in results if r["score"] < 9999]
    if not ok:
        print("[!] 没有有效数据")
        return None
    ok.sort(key=lambda x: x["score"])
    print(f"\n{'='*64}")
    print("[排名] score 越小越好")
    print(f"{'Kp':<7}{'Ki':<7}{'Score':<8}{'稳态误差':<9}{'波动':<7}{'超调':<7}{'不对称':<7}")
    print("-" * 64)
    for r in ok[:10]:
        print(f"{r['kp']:<7.3f}{r['ki']:<7.3f}{r['score']:<8.2f}"
              f"{r['abs_err']:<9.2f}{r['ov']:<7.2f}{r['ov']:<7.2f}{r['asym']:<7.2f}")
    best = ok[0]
    print(f"\n[★ 最优] SpeedKp={best['kp']:.3f}  SpeedKi={best['ki']:.3f}  score={best['score']:.2f}")
    return best


def save_best_plot(best, target):
    try:
        import sys as _sys
        _sys.path.insert(0, str(Path(_sys.executable).parent.parent.parent))
        from daimon_runtime import setup_plot
        setup_plot()
        import matplotlib.pyplot as plt
        import numpy as np

        data = best["data"]
        t = [d[0] for d in data]
        sl = [d[2] for d in data]
        sr = [d[3] for d in data]
        fig, ax = plt.subplots(figsize=(10, 5))
        ax.axhline(target, color="k", ls="--", alpha=0.5, label=f"目标 {target}")
        ax.plot(t, sl, "b", label="实测速L")
        ax.plot(t, sr, "r", label="实测速R")
        ax.set_xlabel("时间 (s)")
        ax.set_ylabel("速度 (脉冲/20ms)")
        ax.set_title(f"最优参数阶跃响应 Kp={best['kp']:.3f} Ki={best['ki']:.3f}")
        ax.legend()
        ax.grid(alpha=0.3)
        CAP_DIR.mkdir(exist_ok=True)
        p = CAP_DIR / f"speed_best_kp{best['kp']:.2f}_ki{best['ki']:.2f}.png"
        fig.savefig(p, bbox_inches="tight", dpi=110)
        plt.close(fig)
        print(f"[图表] {p}")
    except Exception as e:
        print(f"[图表跳过] {e}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--target", type=float, default=40.0, help="阶跃目标速度 0~70")
    ap.add_argument("--duration", type=float, default=3.0, help="每组采集时长(秒)")
    ap.add_argument("--i-know-car-will-move", action="store_true")
    args = ap.parse_args()

    if not args.i_know_car_will_move:
        print("[拒绝] 该脚本会驱动电机，请加 --i-know-car-will-move 确认（建议架空小车）")
        sys.exit(2)

    print(f"[*] 速度环自动调参  端口={args.port} 目标={args.target} 时长={args.duration}s")
    print("[!] 请确认小车已架空（轮子悬空），VOFA 已断开串口")
    input("[按回车开始...]")

    results = []
    ser = open_port(args.port)
    try:
        # 阶段1: Ki=0 扫 Kp
        print("\n[阶段1] Ki=0，扫 SpeedKp")
        for kp in [0.2, 0.4, 0.6, 0.9, 1.3, 1.8]:
            results.append(run_test(ser, kp, 0.0, args.target, args.duration))
        ok1 = [r for r in results if r["score"] < 9999]
        kp_best = min(ok1, key=lambda x: x["score"])["kp"] if ok1 else 0.55

        # 阶段2: 固定 Kp 扫 Ki
        print(f"\n[阶段2] 固定 Kp={kp_best}，扫 SpeedKi")
        for ki in [0.0, 0.02, 0.05, 0.1, 0.2, 0.35]:
            results.append(run_test(ser, kp_best, ki, args.target, args.duration))
        ok2 = [r for r in results if r["score"] < 9999]
        ki_best = min(ok2, key=lambda x: x["score"])["ki"] if ok2 else 0.02

        # 阶段3: 细扫
        print(f"\n[阶段3] 细扫 (Kp={kp_best} 附近, Ki={ki_best} 附近)")
        for kp, ki in [(kp_best * 0.8, ki_best), (kp_best * 1.25, ki_best),
                       (kp_best, ki_best * 0.5), (kp_best, ki_best * 1.5),
                       (kp_best * 1.25, ki_best * 1.5)]:
            results.append(run_test(ser, kp, ki, args.target, args.duration))
    finally:
        stop_car(ser)
        ser.close()

    best = print_ranking(results)
    if best:
        save_best_plot(best, args.target)
        CAP_DIR.mkdir(exist_ok=True)
        rp = CAP_DIR / f"speed_tune_{time.strftime('%H%M%S')}.txt"
        with open(rp, "w", encoding="utf-8") as f:
            f.write(f"# 最优: SpeedKp={best['kp']:.3f} SpeedKi={best['ki']:.3f} score={best['score']:.2f}\n")
            f.write("# Kp, Ki, Score, 稳态误差, 波动, 超调, 不对称\n")
            for r in sorted(results, key=lambda x: x["score"]):
                if r["score"] < 9999:
                    f.write(f"{r['kp']:.3f},{r['ki']:.3f},{r['score']:.2f},"
                            f"{r['abs_err']:.2f},{r['ov']:.2f},{r['ov']:.2f},{r['asym']:.2f}\n")
        print(f"[保存] {rp}")
        print(f"\n[写入代码] APP/app.c SpeedPID_L/R 初始化:")
        print(f"    .Kp = {best['kp']:.3f}f,  .Ki = {best['ki']:.3f}f")


if __name__ == "__main__":
    main()
