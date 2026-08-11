import csv
import statistics
import sys
import time

import serial


PORT = "COM17"
BAUD = 115200
MOTOR = 2
TEST_SPEEDS = [1.0, 2.0, 5.0, 10.0, 20.0, 36.0]
TEST_SECONDS = 4.0
SETTLE_SECONDS = 0.8


def send(port, command):
    port.write((command + "\r\n").encode("ascii"))
    port.flush()


def read_samples(port, duration, target, writer, start_time):
    samples = []
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        line = port.readline().decode("ascii", "replace").strip()
        if not line:
            continue
        parts = line.split(",")
        if len(parts) != 4:
            continue
        try:
            values = [float(item) for item in parts]
        except ValueError:
            continue
        elapsed = time.monotonic() - start_time
        writer.writerow([elapsed, target] + values)
        samples.append(values[3])
    return samples


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "low_speed_positive.csv"
    ki_value = float(sys.argv[2]) if len(sys.argv) > 2 else 0.04
    test_speeds = (
        [float(value) for value in sys.argv[3].split(",")]
        if len(sys.argv) > 3
        else TEST_SPEEDS
    )
    ks_value = float(sys.argv[4]) if len(sys.argv) > 4 else 250.0
    kp_value = float(sys.argv[5]) if len(sys.argv) > 5 else 0.6
    ff_value = float(sys.argv[6]) if len(sys.argv) > 6 else 0.30
    with serial.Serial(PORT, BAUD, timeout=0.1) as port, open(
        csv_path, "w", newline="", encoding="utf-8"
    ) as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "elapsed_s",
                "test_target_rpm",
                "motor1_target_rpm",
                "motor1_actual_rpm",
                "motor2_target_rpm",
                "motor2_actual_rpm",
            ]
        )
        port.reset_input_buffer()
        for command in (
            f"kp2:{kp_value:g}",
            f"ki2:{ki_value:g}",
            f"ff2:{ff_value:g}",
            f"ks2:{ks_value:g}",
            "lpf2:0.25",
            "slew2:10",
        ):
            send(port, command)
            time.sleep(0.12)

        start_time = time.monotonic()
        try:
            for target in test_speeds:
                send(port, "target_speed:0")
                time.sleep(SETTLE_SECONDS)
                send(port, "stop")
                time.sleep(0.15)
                port.reset_input_buffer()
                send(port, f"target_speed{MOTOR}:{target:g}")
                samples = read_samples(
                    port, TEST_SECONDS, target, writer, start_time
                )
                steady = samples[len(samples) // 2 :]
                if steady:
                    print(
                        f"target={target:5.1f} rpm "
                        f"mean={statistics.mean(steady):7.3f} "
                        f"stdev={statistics.pstdev(steady):6.3f} "
                        f"min={min(steady):6.2f} max={max(steady):6.2f} "
                        f"n={len(steady)}",
                        flush=True,
                    )
                else:
                    print(f"target={target:5.1f} rpm no samples", flush=True)
        finally:
            send(port, "target_speed:0")
            time.sleep(0.4)


if __name__ == "__main__":
    main()
