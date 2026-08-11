"""Question 4 balance-at-center test: start q4, log status, report stats.

Usage:
    python serial_q4_test.py [csv_path] [duration_s] [kp] [kd] [max_deg]

Press Ctrl+C to stop early; q4_stop is always sent on exit.
"""

import csv
import os
import sys
import time

import serial


PORT = os.environ.get("Q4_PORT", "COM17")
BAUD = 115200
POLL_INTERVAL_S = 0.1


def send(port, command):
    port.write((command + "\r\n").encode("ascii"))
    port.flush()


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "q4_balance_test.csv"
    duration_s = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
    kp = sys.argv[3] if len(sys.argv) > 3 else None
    kd = sys.argv[4] if len(sys.argv) > 4 else None
    max_deg = sys.argv[5] if len(sys.argv) > 5 else None

    positions = []
    with serial.Serial(PORT, BAUD, timeout=0.05) as port, open(
        csv_path, "w", newline="", encoding="utf-8"
    ) as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "elapsed_ms",
                "state",
                "position_cm",
                "speed_cm_s",
                "beam_cmd_deg",
                "vision_found",
                "vision_age_ms",
                "motor_deg",
                "phase",
                "effort_deg",
            ]
        )
        port.reset_input_buffer()
        if kp is not None:
            send(port, f"q4kp:{kp}")
            time.sleep(0.1)
        if kd is not None:
            send(port, f"q4kd:{kd}")
            time.sleep(0.1)
        if max_deg is not None:
            send(port, f"q4max:{max_deg}")
            time.sleep(0.1)

        send(port, "q4")
        time.sleep(0.1)
        start = time.monotonic()
        try:
            while time.monotonic() - start < duration_s:
                send(port, "q4_status")
                deadline = time.monotonic() + POLL_INTERVAL_S
                while time.monotonic() < deadline:
                    line = port.readline().decode("ascii", "ignore").strip()
                    if not line.startswith("Q4,"):
                        continue
                    fields = line.split(",")[1:]
                    writer.writerow(fields)
                    if len(fields) >= 3:
                        try:
                            positions.append(abs(float(fields[2])))
                        except ValueError:
                            pass
                    print(line)
                    break
                else:
                    continue
        except KeyboardInterrupt:
            pass
        finally:
            send(port, "q4_stop")

    if positions:
        print(
            "samples=%d  max|pos|=%.2f cm  mean|pos|=%.2f cm"
            % (len(positions), max(positions),
               sum(positions) / len(positions))
        )


if __name__ == "__main__":
    main()
