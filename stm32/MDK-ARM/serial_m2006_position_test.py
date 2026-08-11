import csv
import statistics
import sys
import time

import serial


PORT = "COM14"
BAUD = 115200
TARGETS = [0.5, 0.0, -0.5, 0.0, 1.0, 0.0, -1.0, 0.0,
           2.0, 0.0, -2.0, 0.0]
STEP_SECONDS = 2.5


def send(port, command):
    port.write((command + "\r\n").encode("ascii"))
    port.flush()


def main():
    csv_path = (
        sys.argv[1] if len(sys.argv) > 1 else "m2006_position_initial.csv"
    )
    targets = (
        [float(value) for value in sys.argv[2].split(",")]
        if len(sys.argv) > 2
        else TARGETS
    )
    position_min_rpm = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
    position_deadband = float(sys.argv[4]) if len(sys.argv) > 4 else 0.2
    summaries = []
    with serial.Serial(PORT, BAUD, timeout=0.1) as port, open(
        csv_path, "w", newline="", encoding="utf-8"
    ) as output:
        writer = csv.writer(output)
        writer.writerow(
            [
                "elapsed_s",
                "test_target_deg",
                "command_rpm",
                "ramped_target_rpm",
                "actual_output_rpm",
                "rotor_rpm",
                "feedback_current",
                "control_output",
                "target_deg",
                "actual_deg",
                "position_enable",
            ]
        )

        port.reset_input_buffer()
        for command in (
            "target_speed:0",
            "stop",
            "poskp:1",
            f"posdead:{position_deadband:g}",
            f"posmin:{position_min_rpm:g}",
            "posmax:15",
            "zero",
        ):
            send(port, command)
            time.sleep(0.15)

        started = time.monotonic()
        try:
            for target in targets:
                send(port, f"target_pos:{target:g}")
                time.sleep(0.15)
                samples = []
                deadline = time.monotonic() + STEP_SECONDS

                while time.monotonic() < deadline:
                    line = port.readline().decode("ascii", "ignore").strip()
                    try:
                        values = [float(item) for item in line.split(",")]
                    except ValueError:
                        continue
                    if len(values) != 9:
                        continue
                    writer.writerow(
                        [time.monotonic() - started, target] + values
                    )
                    samples.append(values)

                if samples:
                    positions = [sample[7] for sample in samples]
                    steady = positions[-10:]
                    summaries.append(
                        (
                            target,
                            statistics.mean(steady),
                            min(positions),
                            max(positions),
                            max(abs(sample[2]) for sample in samples),
                        )
                    )
        finally:
            send(port, "target_pos:0")
            time.sleep(2.5)
            send(port, "stop")
            time.sleep(0.3)

    for target, mean, minimum, maximum, peak_speed in summaries:
        print(
            f"target={target:6.2f} deg steady={mean:7.3f} deg "
            f"min={minimum:7.3f} max={maximum:7.3f} "
            f"peak_speed={peak_speed:6.2f} rpm",
            flush=True,
        )


if __name__ == "__main__":
    main()
