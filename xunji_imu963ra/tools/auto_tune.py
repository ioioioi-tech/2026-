# -*- coding: utf-8 -*-
"""
角度环PID自动调参脚本 (COM23)
用法:
  架空调试(推荐): python tools/auto_tune.py --port COM23 --mode bench --duration 3
  场地调试:       python tools/auto_tune.py --port COM23 --mode field --duration 2

流程:
  1. 把小车转到目标航向(如180°)
  2. 运行脚本
  3. 脚本自动扫描AngleKp/Kd，采集数据，评分
  4. 输出最优参数，可直接写入代码

注意: bench模式需把小车架起来(轮子悬空)，全自动运行
      field模式每次测完自动停车，按回车开始下一组
"""
import argparse
import sys
import time
import statistics
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAP_DIR = ROOT / "captures"
BAUD = 115200


def open_port(port: str) -> serial.Serial:
    ser = serial.Serial(port, BAUD, timeout=0.1)
    ser.reset_input_buffer()
    return ser


def send_cmd(ser: serial.Serial, cmd: str):
    """发送指令，重复两次防丢"""
    for _ in range(2):
        ser.write((cmd + "\r\n").encode("ascii"))
        time.sleep(0.15)


def collect_data(ser: serial.Serial, duration: float):
    """采集串口数据，返回(t, yaw)列表"""
    rows = []
    t0 = time.time()
    while time.time() - t0 < duration:
        line = ser.readline().decode("ascii", "replace").strip()
        if not line:
            continue
        parts = line.split(",")
        if len(parts) >= 5:
            try:
                yaw = float(parts[4])  # yaw是第5列
                rows.append((time.time() - t0, yaw))
            except ValueError:
                pass
    return rows


def analyze_yaw(data):
    """分析航向稳定性，返回评分字典"""
    if len(data) < 10:
        return {"score": 9999, "std": 9999, "max": 9999, "n": len(data)}

    yaws = [d[1] for d in data]
    # 解卷绕
    import numpy as np
    yaws_unwrapped = np.rad2deg(np.unwrap(np.deg2rad(np.array(yaws))))
    yaw_err = yaws_unwrapped - yaws_unwrapped[0]

    std_err = float(np.std(yaw_err))
    max_err = float(np.max(np.abs(yaw_err)))
    final_err = float(yaw_err[-1])

    # 评分：标准差权重高，最大偏差权重中等，最终偏差权重低
    score = std_err * 3.0 + max_err * 1.0 + abs(final_err) * 0.5

    return {
        "score": score,
        "std": std_err,
        "max": max_err,
        "final": final_err,
        "n": len(data),
    }


def run_test(ser, kp, kd, duration, mode):
    """执行一次测试，返回评分结果"""
    print(f"\n  → 测试 Kp={kp:.2f}, Kd={kd:.2f} ...", end=" ", flush=True)

    # 1. 设置PID参数
    send_cmd(ser, f"slider,AngleKp,{kp:.2f}")
    time.sleep(0.1)
    send_cmd(ser, f"slider,AngleKd,{kd:.2f}")
    time.sleep(0.1)

    # 2. 发送holdyaw让小车锁定当前航向直走
    send_cmd(ser, "button,holdyaw,1")
    time.sleep(0.2)

    # 3. 采集数据
    data = collect_data(ser, duration)

    # 4. 停车
    for _ in range(3):
        ser.write(("button,holdyaw,0\r\n").encode("ascii"))
        time.sleep(0.15)

    # 5. 分析
    result = analyze_yaw(data)
    result["kp"] = kp
    result["kd"] = kd
    print(f"score={result['score']:.2f} (std={result['std']:.2f}° max={result['max']:.2f}°)")

    if mode == "field":
        input("  [按回车开始下一组测试...]")

    return result


def grid_search_kp(ser, kps, kd_fixed, duration, mode):
    """固定Kd，扫描Kp"""
    results = []
    print(f"\n{'='*50}")
    print(f"[阶段1] 粗调Kp (固定Kd={kd_fixed})")
    print(f"{'='*50}")
    for kp in kps:
        r = run_test(ser, kp, kd_fixed, duration, mode)
        results.append(r)
    return results


def grid_search_kd(ser, kds, kp_fixed, duration, mode):
    """固定Kp，扫描Kd"""
    results = []
    print(f"\n{'='*50}")
    print(f"[阶段2] 粗调Kd (固定Kp={kp_fixed})")
    print(f"{'='*50}")
    for kd in kds:
        r = run_test(ser, kp_fixed, kd, duration, mode)
        results.append(r)
    return results


def fine_tune(ser, kp_best, kd_best, duration, mode):
    """细调：在最优值附近小范围扫描"""
    results = []
    print(f"\n{'='*50}")
    print(f"[阶段3] 细调 (Kp={kp_best}±0.2, Kd={kd_best}±0.05)")
    print(f"{'='*50}")

    # 细调Kp
    kp_fine = [max(0.1, kp_best - 0.2), kp_best, kp_best + 0.2]
    for kp in kp_fine:
        r = run_test(ser, kp, kd_best, duration, mode)
        results.append(r)

    # 细调Kd
    kd_fine = [max(0.0, kd_best - 0.05), kd_best, kd_best + 0.05]
    for kd in kd_fine:
        r = run_test(ser, kp_best, kd, duration, mode)
        results.append(r)

    return results


def print_ranking(all_results):
    """打印参数排名"""
    print(f"\n{'='*60}")
    print("[最终排名] 按评分从优到劣（score越小越好）")
    print(f"{'='*60}")
    print(f"{'排名':<4} {'Kp':<6} {'Kd':<6} {'Score':<8} {'Std':<8} {'Max':<8}")
    print("-" * 60)

    sorted_results = sorted(all_results, key=lambda x: x["score"])
    for i, r in enumerate(sorted_results[:10], 1):
        print(f"{i:<4} {r['kp']:<6.2f} {r['kd']:<6.2f} {r['score']:<8.2f} {r['std']:<8.2f} {r['max']:<8.2f}")

    best = sorted_results[0]
    print(f"\n[★ 最优参数] AngleKp={best['kp']:.2f}, AngleKd={best['kd']:.2f}")
    print(f"             评分={best['score']:.2f} (std={best['std']:.2f}° max={best['max']:.2f}°)")
    print(f"\n[写入代码] 修改 APP/app.c 中 AnglePID_SetWalkGains():")
    print(f"    AnglePID.Kp = {best['kp']:.2f}f;")
    print(f"    AnglePID.Ki = 0.0f;")
    print(f"    AnglePID.Kd = {best['kd']:.2f}f;")
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23", help="串口号")
    ap.add_argument("--mode", choices=["bench", "field"], default="bench",
                    help="bench=架空调试(全自动), field=场地调试(半自动)")
    ap.add_argument("--duration", type=float, default=3.0,
                    help="每组测试时长(秒)，bench建议3秒，field建议2秒")
    args = ap.parse_args()

    print(f"[*] 角度环PID自动调参")
    print(f"[*] 串口: {args.port}, 模式: {args.mode}, 单次时长: {args.duration}s")

    if args.mode == "bench":
        print("[!] 请确保小车已架起来(轮子悬空)，准备开始全自动扫描...")
        input("[按回车确认开始...]")
    else:
        print("[!] 请把小车放到场地中间，转到目标航向(如180°)")
        print("    每次测试后会自动停车，按回车开始下一组")
        input("[按回车确认开始...]")

    all_results = []

    with open_port(args.port) as ser:
        # 先恢复默认参数
        send_cmd(ser, "slider,AngleKp,1.0")
        send_cmd(ser, "slider,AngleKd,0.2")
        time.sleep(0.3)

        # ---- 阶段1：粗调Kp ----
        kp_candidates = [0.3, 0.5, 0.8, 1.0, 1.3, 1.6, 2.0, 2.5, 3.0]
        results_kp = grid_search_kp(ser, kp_candidates, 0.2, args.duration, args.mode)
        all_results.extend(results_kp)
        kp_best = min(results_kp, key=lambda x: x["score"])["kp"]

        # ---- 阶段2：粗调Kd ----
        kd_candidates = [0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5]
        results_kd = grid_search_kd(ser, kd_candidates, kp_best, args.duration, args.mode)
        all_results.extend(results_kd)
        kd_best = min(results_kd, key=lambda x: x["score"])["kd"]

        # ---- 阶段3：细调 ----
        results_fine = fine_tune(ser, kp_best, kd_best, args.duration, args.mode)
        all_results.extend(results_fine)

        # ---- 恢复默认参数 ----
        send_cmd(ser, "slider,AngleKp,1.0")
        send_cmd(ser, "slider,AngleKd,0.2")

    # ---- 输出结果 ----
    best = print_ranking(all_results)

    # 保存结果到文件
    CAP_DIR.mkdir(exist_ok=True)
    result_path = CAP_DIR / f"tune_result_{time.strftime('%H%M%S')}.txt"
    with open(result_path, "w", encoding="utf-8") as f:
        f.write("# AnglePID Walk Gains Auto-Tune Result\n")
        f.write(f"# Optimal: Kp={best['kp']:.2f}, Kd={best['kd']:.2f}\n")
        f.write("# Update app.c AnglePID_SetWalkGains():\n")
        f.write(f"#   AnglePID.Kp = {best['kp']:.2f}f;\n")
        f.write(f"#   AnglePID.Kd = {best['kd']:.2f}f;\n")
        f.write("\n# All results (sorted by score):\n")
        f.write("# Kp, Kd, Score, Std, Max, Final\n")
        for r in sorted(all_results, key=lambda x: x["score"]):
            f.write(f"{r['kp']:.2f}, {r['kd']:.2f}, {r['score']:.2f}, {r['std']:.2f}, {r['max']:.2f}, {r['final']:.2f}\n")
    print(f"\n[保存] 详细结果: {result_path}")


if __name__ == "__main__":
    main()
