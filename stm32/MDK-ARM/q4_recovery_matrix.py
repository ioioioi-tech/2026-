"""Q4 recovery-time matrix test: displace ball to several offsets, start q4,
measure time to recover within +-0.8 / +-0.5 cm of O.

Usage: Q4_PORT=COM23 python q4_recovery_matrix.py [offsets_csv]
Default offsets: 2,-2,3.5,-3.5
"""

import csv
import os
import sys
import time

import serial

PORT = os.environ.get("Q4_PORT", "COM17")
BAUD = 115200
OFFSETS = (
    [float(x) for x in sys.argv[1].split(",")]
    if len(sys.argv) > 1
    else [2.0, -2.0, 3.5, -3.5]
)
LOG_SECONDS = 8.0
POLL = 0.09


def send(port, cmd):
    port.write((cmd + "\r\n").encode("ascii"))
    port.flush()


def read_pos(port):
    port.reset_input_buffer()
    send(port, "q4_status")
    time.sleep(0.3)
    data = port.read(port.in_waiting or 1).decode("ascii", "ignore")
    for line in data.splitlines():
        if line.startswith("Q4,"):
            return float(line.split(",")[3])
    return None


def kick_toward(port, offset, tol=0.5, max_kicks=12):
    """Displace ball to offset using open-loop tilts. Returns True on success."""
    for _ in range(max_kicks):
        p = read_pos(port)
        if p is None:
            continue
        print("    placing: pos=%+.2f" % p, flush=True)
        if abs(p - offset) <= tol:
            send(port, "stop")
            time.sleep(0.3)
            return True
        # beam + rolls ball negative, beam - rolls positive
        if p < offset:
            angle = -12 if abs(offset - p) < 3 else -15
        else:
            angle = 12 if abs(offset - p) < 3 else 15
        send(port, "target_pos:%d" % angle)
        time.sleep(0.45)
        send(port, "target_pos:0")
        time.sleep(0.8)
    send(port, "stop")
    return False


def start_q4(port):
    for _ in range(4):
        send(port, "q4")
        time.sleep(0.4)
        data = port.read(port.in_waiting or 1).decode("ascii", "ignore")
        if "q4_started" in data:
            return True
        time.sleep(0.5)
    return False


def log_run(port, seconds):
    rows = []
    start = time.monotonic()
    port.reset_input_buffer()
    while time.monotonic() - start < seconds:
        send(port, "q4_status")
        deadline = time.monotonic() + POLL
        while time.monotonic() < deadline:
            line = port.readline().decode("ascii", "ignore").strip()
            if line.startswith("Q4,"):
                rows.append(line.split(",")[1:])
                break
    return rows


def analyze(rows):
    if not rows:
        return None
    t0 = int(rows[0][0])
    pos = [float(r[2]) for r in rows]
    t = [int(r[0]) - t0 for r in rows]
    res = {"start": pos[0], "max": max(abs(p) for p in pos)}
    for thr, key in ((0.8, "t08"), (0.5, "t05")):
        res[key] = None
        for i in range(len(pos)):
            if all(abs(p) <= thr for p in pos[i : i + 11]):
                res[key] = t[i] / 1000.0
                break
    res["end"] = pos[-1]
    return res


def main():
    results = []
    with serial.Serial(PORT, BAUD, timeout=0.05) as port:
        port.reset_input_buffer()
        for offset in OFFSETS:
            print("offset %+.1f:" % offset, flush=True)
            send(port, "q4_stop")
            time.sleep(0.3)
            if not kick_toward(port, offset):
                print("    placement failed, skip", flush=True)
                continue
            p = read_pos(port)
            print("    placed at %s, starting q4" % p, flush=True)
            if not start_q4(port):
                print("    q4 start rejected, skip", flush=True)
                continue
            rows = log_run(port, LOG_SECONDS)
            send(port, "q4_stop")
            time.sleep(0.3)
            res = analyze(rows)
            if res:
                res["offset"] = offset
                results.append(res)
                print(
                    "    start=%+.2f max=%.2f t(+-0.8)=%s t(+-0.5)=%s end=%+.2f"
                    % (
                        res["start"],
                        res["max"],
                        ("%.2fs" % res["t08"]) if res["t08"] is not None else ">8s",
                        ("%.2fs" % res["t05"]) if res["t05"] is not None else ">8s",
                        res["end"],
                    ),
                    flush=True,
                )
    with open("MDK-ARM/q4_recovery_matrix.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["offset", "start", "max_abs", "t_0.8_s", "t_0.5_s", "end"])
        for r in results:
            w.writerow(
                [r["offset"], r["start"], r["max"], r["t08"], r["t05"], r["end"]]
            )
    print("\nsummary:")
    for r in results:
        print(
            "  offset=%+.1f start=%+.2f max=%.2f t0.8=%s t0.5=%s end=%+.2f"
            % (
                r["offset"],
                r["start"],
                r["max"],
                ("%.2fs" % r["t08"]) if r["t08"] is not None else ">8s",
                ("%.2fs" % r["t05"]) if r["t05"] is not None else ">8s",
                r["end"],
            )
        )


if __name__ == "__main__":
    main()
