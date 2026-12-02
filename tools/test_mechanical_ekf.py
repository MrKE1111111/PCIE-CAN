#!/usr/bin/env python3
"""Run six position_sine excitations per joint and estimate J, B, Cm and T0."""

import argparse
import csv
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import time
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
CONSOLE = ROOT / "build" / "motor_console"
IDENTIFY = ROOT / "build" / "mechanical_identify"
FEEDBACK = ROOT / "feedback"

# Entries follow test order: motor type, default index.
DEFAULT_MOTORS = (("70", "00"), ("85", "03"), ("50", "17"), ("50L", "13"))
DEFAULT_DURATION_MS = 120000
DEFAULT_REPEATS = 2
# Amplitude (rad), frequency (Hz).
EXCITATIONS = ((0.60, 0.5), (0.90, 0.5), (1.20, 0.5),
               (0.30, 1.0), (0.60, 1.0), (0.40, 1.5))
PARAMETERS = ("J_kg_m2", "B_Nm_per_rad_s", "Cm_Nm", "T0_Nm",
              "J_std_kg_m2", "speed_innovation_rms_rad_s", "updates", "forward", "reverse")
PROMPT = re.compile(rb"(?m)^motor\[POWER-(ON|OFF)\]> ")
SAVED_CSV = re.compile(r"(?m)^feedback_stop: saved=(.+) samples=(\d+) dropped=(\d+)$")
POWER_OFF = r"(?m)^power_off: done total=1 success=1 failed=0\b"


class Console:
    def __init__(self, log):
        self.log = log
        self.pending = b""
        self.power = None
        self.at_prompt = False
        self.process = subprocess.Popen(
            ["stdbuf", "-oL", "-eL", str(CONSOLE), "--language", "en"],
            cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            bufsize=0, start_new_session=True,
        )

    def read_prompt(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            match = PROMPT.search(self.pending)
            if match is not None:
                message = self.pending[:match.start()].decode(errors="replace")
                self.pending = self.pending[match.end():]
                self.power = match[1].decode()
                self.at_prompt = True
                return message
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.process.stdout], [], [], remaining)[0]:
                raise RuntimeError("motor_console did not return to its prompt")
            chunk = os.read(self.process.stdout.fileno(), 8192)
            if not chunk:
                raise RuntimeError("motor_console exited unexpectedly")
            self.log.write(chunk)
            self.pending += chunk

    def send(self, command):
        data = (command + "\n").encode()
        self.log.write(b"\n>>> " + data)
        self.at_prompt = False
        self.process.stdin.write(data)

    def command(self, command, timeout=20):
        if not self.at_prompt:
            raise RuntimeError("motor_console is not ready")
        self.send(command)
        return self.read_prompt(timeout)

    def stop(self):
        """Ask the console to power off, falling back to its interrupt handler."""
        off = self.power == "OFF" and self.at_prompt
        try:
            if self.at_prompt and self.power == "ON":
                response = self.command("power_off", timeout=20)
                off = self.power == "OFF" and re.search(POWER_OFF, response) is not None
            if off:
                self.send("quit")
        except (OSError, RuntimeError) as error:
            print(f"Shutdown command: {error}", file=sys.stderr)

        if not off and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        try:
            output, _ = self.process.communicate(timeout=25)
        except subprocess.TimeoutExpired:
            self.process.kill()
            output, _ = self.process.communicate()
        self.log.write(output or b"")
        off |= re.search(POWER_OFF, (output or b"").decode(errors="replace")) is not None
        if not off:
            print("Power off could not be confirmed. Check the rig power.", file=sys.stderr)
        return off and self.process.returncode == 0


def require(pattern, response, message):
    match = re.search(pattern, response)
    if match is None:
        raise RuntimeError(message)
    return match


def parse_index(value):
    if re.fullmatch(r"[0-9]{1,2}", value) is None:
        raise argparse.ArgumentTypeError("motor index must be a decimal number in 0..99")
    return value.zfill(2)


def motor_row(response, model, index):
    row = require(
        rf"(?m)^\s*{index}\s+(\d+)\s+(\d+)\s+{re.escape(model)}\s+\S+\s+([YN])\s+([YN])(?:\s|$)",
        response, f"motor {index}: expected model {model} in motor_console topology",
    )
    return int(row[1]), int(row[2]), row[3], row[4]


def check_config(selection, duration_ms, repeats):
    response = subprocess.check_output(
        [str(CONSOLE), "--language", "en", "--check-config"], cwd=ROOT, text=True, timeout=15,
    )
    motors = []
    for model, index in selection:
        bus, node_id, _, _ = motor_row(response, model, index)
        motors.append((model, index, bus, node_id))
        match = require(
            rf"(?m)^\s*closed-loop parameters type={re.escape(model)}\s+.*\bmax_vel=(\S+)",
            response, f"motor {index}: missing closed-loop settings",
        )
        max_velocity = float(match[1])
        for amplitude, frequency in EXCITATIONS:
            if 2 * math.pi * frequency * amplitude > max_velocity:
                raise RuntimeError(f"motor {index}: {amplitude:g} rad at {frequency:g} Hz "
                                   f"exceeds control_max_vel={max_velocity:g}")
    order = " -> ".join(f"{model}/{index} CAN{bus} ID {node_id}"
                        for model, index, bus, node_id in motors)
    print(f"Configured motor order: {order}")
    recordings = len(motors) * len(EXCITATIONS) * repeats
    print(f"{repeats} runs per excitation, up to {recordings} recordings, "
          f"up to {recordings * duration_ms / 60000:g} minutes of commanded motion")
    print("The test selects online motors after power_on.")
    for number, (amplitude, frequency) in enumerate(EXCITATIONS, 1):
        peak = 2 * math.pi * frequency * amplitude
        print(f"{number}: A={amplitude:g} rad, f={frequency:g} Hz, peak={peak:.3f} rad/s, "
              f"peak acceleration={peak * 2 * math.pi * frequency:.3f} rad/s^2, {duration_ms} ms")
    return motors


def record_trial(console, motor, trial, repetition, duration_ms, recordings):
    model, index, bus, node_id = motor
    amplitude, frequency = EXCITATIONS[trial - 1]
    require(rf"(?m)^feedback_start: index={index} bus={bus} id={node_id} file=.+$",
            console.command(f"feedback_start {index}"),
            f"motor {index}: feedback_start failed on trial {trial}, repeat {repetition}")
    response = console.command(f"position_sine {index} {amplitude:g} {frequency:g} {duration_ms}",
                               timeout=duration_ms / 1000 + 30)
    saved = require(SAVED_CSV, console.command("feedback_stop"),
                    f"motor {index}: feedback_stop did not report a saved CSV")
    record = {
        "model": model, "index": index, "bus": bus, "can_id": node_id,
        "trial": trial, "repeat": repetition, "amplitude_rad": amplitude, "frequency_hz": frequency,
        "duration_ms": duration_ms, "samples": int(saved[2]), "dropped": int(saved[3]),
        "feedback_csv": saved[1],
        "status": "recorded",
    }
    recordings.append(record)
    require(rf"(?m)^position_sine: done index={index} updates=[1-9]\d* result=success$",
            response, f"motor {index}: position_sine failed on trial {trial}, repeat {repetition}")
    if record["samples"] == 0 or not Path(saved[1]).is_file():
        raise RuntimeError(f"motor {index}: no usable recording on trial {trial}, repeat {repetition}")
    record["status"] = "ready"


def collect(console, motors, duration_ms, repeats, recordings):
    console.read_prompt(timeout=20)
    console.command("power_on", timeout=120)
    if console.power != "ON":
        raise RuntimeError("power_on failed")
    response = console.command("motor_list")
    online_motors = []
    for motor in motors:
        model, index, bus, node_id = motor
        actual_bus, actual_id, online, enabled = motor_row(response, model, index)
        if (actual_bus, actual_id) != (bus, node_id):
            raise RuntimeError(f"motor {index}: expected CAN{bus}, ID {node_id}")
        if online != "Y":
            print(f"Skip offline motor {index} ({model}), CAN{bus}, ID {node_id}", flush=True)
            continue
        if enabled != "N":
            raise RuntimeError(f"motor {index} must be disabled at CAN{bus}, ID {node_id}")
        online_motors.append(motor)
    if not online_motors:
        raise RuntimeError("none of the selected motors are online")

    order = " -> ".join(f"{model}/{index} CAN{bus} ID {node_id}"
                        for model, index, bus, node_id in online_motors)
    print(f"Online motor order: {order}", flush=True)
    total_recordings = len(online_motors) * len(EXCITATIONS) * repeats
    print(f"{repeats} runs per excitation, {total_recordings} recordings, "
          f"{total_recordings * duration_ms / 60000:g} minutes of commanded motion", flush=True)
    for motor in online_motors:
        model, index, bus, node_id = motor
        console.command(f"mit_enable_single {index}", timeout=75)
        if motor_row(console.command("motor_list"), model, index) != (bus, node_id, "Y", "Y"):
            raise RuntimeError(f"motor {index} enable was not confirmed")
        for trial in range(1, len(EXCITATIONS) + 1):
            for repetition in range(1, repeats + 1):
                print(f"Motor {index} ({model}), excitation {trial}/{len(EXCITATIONS)}, "
                      f"repeat {repetition}/{repeats}", flush=True)
                record_trial(console, motor, trial, repetition, duration_ms, recordings)

        console.command(f"mit_disable_single {index}", timeout=75)
        if motor_row(console.command("motor_list"), model, index) != (bus, node_id, "Y", "N"):
            raise RuntimeError(f"motor {index} disable was not confirmed")


def summarize(recordings, summary):
    failures = 0
    with summary.open("x", newline="") as output:
        fields = [*recordings[0], *PARAMETERS, "detail"]
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        for row in recordings:
            if row["status"] == "ready":
                command = [str(IDENTIFY), "--estimate-t0", row["feedback_csv"]]
                try:
                    proc = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=30)
                    estimates = dict(re.findall(r"\b(\w+)=([-+\d.eE]+)", proc.stdout))
                    if proc.returncode == 0 and all(key in estimates for key in PARAMETERS):
                        row.update({key: estimates[key] for key in PARAMETERS})
                        row["status"] = "ok"
                    else:
                        row["status"] = "identify_failed"
                        row["detail"] = proc.stderr.strip() or proc.stdout.strip()
                except (OSError, subprocess.TimeoutExpired) as error:
                    row["status"] = "identify_failed"
                    row["detail"] = str(error)
            else:
                row["status"] = "motion_failed"
            failures += row["status"] != "ok"
            writer.writerow(row)
            if row["status"] == "ok":
                values = " ".join(f"{key}={row[key]}" for key in PARAMETERS[:4])
            else:
                values = row.get("detail", row["status"])
            print(f'{row["index"]} trial {row["trial"]} repeat {row["repeat"]}: '
                  f'{values} (dropped={row["dropped"]})')
    print(f"Summary: {summary}")
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for model, index in DEFAULT_MOTORS:
        parser.add_argument(f"--index-{model.lower()}", type=parse_index, default=index, metavar="INDEX",
                            help=f"logical index of the {model} motor (default: %(default)s)")
    parser.add_argument("--duration-ms", type=int, default=DEFAULT_DURATION_MS,
                        help="time per run, in milliseconds (default: %(default)s)")
    parser.add_argument("--repeats", type=int, default=DEFAULT_REPEATS,
                        help="runs per excitation (default: %(default)s)")
    parser.add_argument("--dry-run", action="store_true", help="validate config and print the test plan")
    args = parser.parse_args()
    if not 10 <= args.duration_ms <= 600000:
        parser.error("--duration-ms must be in 10..600000")
    if args.repeats < 1:
        parser.error("--repeats must be at least 1")
    selection = [(model, getattr(args, f"index_{model.lower()}")) for model, _ in DEFAULT_MOTORS]
    if len({index for _, index in selection}) != len(selection):
        parser.error("each motor must use a distinct index")

    recordings = []
    complete = False
    shutdown_ok = False
    try:
        motors = check_config(selection, args.duration_ms, args.repeats)
        if args.dry_run:
            return 0
        if os.geteuid() != 0:
            raise RuntimeError("run the hardware test with sudo")
        if not os.access(IDENTIFY, os.X_OK):
            raise RuntimeError(f"build the mechanical_identify target first: {IDENTIFY}")
        probe = subprocess.run(["pgrep", "-x", "motor_console"], stdout=subprocess.DEVNULL)
        if probe.returncode != 1:
            raise RuntimeError("close any existing motor_console before testing")
        FEEDBACK.mkdir(exist_ok=True)
        name = f"ekf_sequence_{datetime.now():%Y%m%d_%H%M%S_%f}"
        log_path = CONSOLE.parent / f"{name}.log"
        with log_path.open("xb", buffering=0) as log:
            print(f"Console log: {log_path}", flush=True)
            console = Console(log)
            try:
                collect(console, motors, args.duration_ms, args.repeats, recordings)
                complete = True
            finally:
                shutdown_ok = console.stop()
    except (KeyboardInterrupt, InterruptedError):
        print("Test interrupted.", file=sys.stderr)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        print(f"Test failed: {error}", file=sys.stderr)

    failures = summarize(recordings, FEEDBACK / f"{name}.csv") if recordings else 0
    return 0 if complete and shutdown_ok and not failures else 1


def interrupt(_signal, _frame):
    raise InterruptedError


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupt)
    sys.exit(main())
