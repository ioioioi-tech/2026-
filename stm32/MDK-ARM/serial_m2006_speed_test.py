import csv
import statistics
import sys
import time

import serial


PORT = "COM14"
BAUD = 115200
TEST_SECONDS = 3.5


def send(port, command):
    port.write((command + "\r\n").encode("ascii"))
    port.flush()


def main():
    speeds = [float(value) for value in sys.argv[1].split(",")]
    csv_path = sys.argv[2] if len(sys.argv) > 2 else "m2006_speed_test.csv"
    kp = float(sys.argv[3]) if len(sys.argv) > 3 else 1.5
    ki = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
    ff = float(sys.argv[5]) if len(sys.argv) > 5 else 0.7
    ks = float(sys.argv[6]) if len(sys.argv) > 6 else 0.0
    lpf = float(sys.argv[7]) if len(sys.argv) > 7 else 0.25

    with serial.Serial(PORT, BAUD, timeout=0.1) as port, open(
        csv_path, "w", newline="", encoding="utf-8"
    ) as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "elapsed_s",
                "test_target_rpm",
                "command_rpm",
                "ramped_target_rpm",
                "actual_output_rpm",
                "rotor_rpm",
                "feedback_current",
                "control_output",
            ]
        )
        port.reset_input_buffer()
        for command in (
            "stop",
            f"ki:{ki:g}",
            f"kp:{kp:g}",
            f"ff:{ff:g}",
            f"ks:{ks:g}",
            f"lpf:{lpf:g}",
            "slew:1",
        ):
            send(port, command)
            time.sleep(0.15)

        started = time.monotonic()
        try:
            for target in speeds:
                send(port, "target_speed:0")
                time.sleep(0.8)
                send(port, "stop")
                time.sleep(0.15)
                port.reset_input_buffer()
                send(port, f"target_speed:{target:g}")

                samples = []
                deadline = time.monotonic() + TEST_SECONDS
                while time.monotonic() < deadline:
                    line = port.readline().decode("ascii", "ignore").strip()
                    try:
                        values = [float(item) for item in line.split(",")]
                    except ValueError:
                        continue
                    if len(values) != 6:
                        continue
                    writer.writerow(
                        [time.monotonic() - started, target] + values
                    )
                    samples.append(values)

                steady = samples[len(samples) // 2 :]
                if steady:
                    actual = [sample[2] for sample in steady]
                    print(
                        f"target={target:6.1f} "
                        f"mean={statistics.mean(actual):7.3f} "
                        f"stdev={statistics.pstdev(actual):6.3f} "
                        f"min={min(actual):6.2f} max={max(actual):6.2f} "
                        f"out_max={max(abs(sample[5]) for sample in samples):6.0f}",
                        flush=True,
                    )
        finally:
            send(port, "target_speed:0")
            time.sleep(0.8)
            send(port, "stop")
            time.sleep(0.3)


if __name__ == "__main__":
    main()
