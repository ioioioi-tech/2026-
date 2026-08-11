import csv
import statistics
import sys
import time

import serial


PORT = "COM17"
BAUD = 115200
TARGETS = [2.0, 0.0, -2.0, 0.0]
STEP_SECONDS = 2.5


def send(port, command):
    port.write((command + "\r\n").encode("ascii"))
    port.flush()


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "position_small_step_min2.csv"
    targets = (
        [float(value) for value in sys.argv[2].split(",")]
        if len(sys.argv) > 2
        else TARGETS
    )
    position_min_rpm = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
    position_deadband = float(sys.argv[4]) if len(sys.argv) > 4 else 0.2
    summaries = []
    with serial.Serial(PORT, BAUD, timeout=0.1) as port, open(
        csv_path, "w", newline="", encoding="utf-8"
    ) as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "elapsed_s",
                "command_position_deg",
                "motor1_target_rpm",
                "motor1_actual_rpm",
                "motor2_target_rpm",
                "motor2_actual_rpm",
                "motor2_target_deg",
                "motor2_actual_deg",
            ]
        )
        port.reset_input_buffer()
        for command in (
            "poskp2:2",
            f"posdead2:{position_deadband:g}",
            f"posmin2:{position_min_rpm:g}",
            "posmax2:30",
        ):
            send(port, command)
            time.sleep(0.15)
        send(port, "zero2")
        time.sleep(0.3)
        start = time.monotonic()
        try:
            for target in targets:
                send(port, f"pos2:{target:g}")
                time.sleep(0.15)
                samples = []
                deadline = time.monotonic() + STEP_SECONDS
                while time.monotonic() < deadline:
                    line = port.readline().decode("ascii", "replace").strip()
                    parts = line.split(",")
                    if len(parts) != 6:
                        continue
                    try:
                        values = [float(item) for item in parts]
                    except ValueError:
                        continue
                    writer.writerow([time.monotonic() - start, target] + values)
                    samples.append(values)
                if samples:
                    positions = [sample[5] for sample in samples]
                    steady = positions[-10:]
                    summaries.append(
                        (
                            target,
                            statistics.mean(steady),
                            min(positions),
                            max(positions),
                            max(abs(sample[3]) for sample in samples),
                        )
                    )
        finally:
            send(port, "pos2:0")
            time.sleep(2.5)
            send(port, "target_speed:0")
            time.sleep(0.3)

    for target, mean, minimum, maximum, max_speed in summaries:
        print(
            f"target={target:6.2f} deg steady={mean:7.3f} deg "
            f"min={minimum:7.3f} max={maximum:7.3f} "
            f"peak_speed={max_speed:6.2f} rpm"
        )


if __name__ == "__main__":
    main()
