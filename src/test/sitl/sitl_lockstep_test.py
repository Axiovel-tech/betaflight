#!/usr/bin/env python3
"""Determinism test for the lockstep mode of SITL.

Each run boots a new SITL process with an empty working directory and sends the
same scripted vehicle states and RC packets: gyro calibration, arm, stick and
throttle movements with vibration on the sensors, disarm. The motor packets and
the blackbox log of all runs must be identical, byte for byte. Half of the runs
have a CPU load in the background.

Then a control test runs SITL without lockstep, with the same script in real
time. Its runs must be different from each other. This shows that the comparison
can fail.

Protocol of the lockstep mode, as seen from a simulator:
  1. Send the RC packet for time t, if there is one, to the state port (UDP 9003)
     from the socket that sends the state packets. SITL also reads the usual RC
     port (UDP 9004), but the network does not keep the order between two ports.
  2. Send the state packet for time t (UDP 9003).
  3. Wait for the answer (UDP 9001 and 9002). It contains the motor output at
     time t. Do not send the next state packet before the answer arrives.

Usage:
  sitl_lockstep_test.py --binary obj/main/betaflight_SITL.elf
"""

import argparse
import hashlib
import math
import multiprocessing
import os
import random
import re
import select
import socket
import struct
import subprocess
import sys
import tempfile
import time

PWM_RAW_PORT = 9001
PWM_PORT = 9002
FDM_PORT = 9003
RC_PORT = 9004

RC_INTERVAL_S = 0.004
ARM_S = 2.0
FLY_AFTER_ARM_S = 0.5
LAND_TIME_S = 0.5       # throttle low, then disarm, at the end of the script
GRAVITY = 9.80665
LEVEL_NORTH_QUAT = (math.sqrt(0.5), 0.0, 0.0, -math.sqrt(0.5))
GYRO_RATE_HZ = 8000

CONFIG = """
set pwr_on_arm_grace = 0
set small_angle = 180
set runaway_takeoff_prevention = OFF
set gps_provider = VIRTUAL
set mag_calibration = 1,1,1
set pid_process_denom = {denom}
set blackbox_device = VIRTUAL
set blackbox_sample_rate = 1/1
set debug_mode = {debug_mode}
aux 0 0 0 1700 2100 0 0
"""


class Script:
    """The vehicle states and RC packets as a function of the step number only."""

    def __init__(self, rate_hz, duration_s, arm_s=ARM_S):
        self.arm_s = arm_s
        self.fly_s = arm_s + FLY_AFTER_ARM_S
        rng = random.Random(1)
        self.packets = []
        self.steps = round(rate_hz * duration_s)
        rc_every = max(1, round(rate_hz * RC_INTERVAL_S))
        for step in range(self.steps):
            t = step / rate_hz
            rc = self.rc(t, duration_s) if step % rc_every == 0 else None
            self.packets.append((t, rc, self.state(t, duration_s, rng)))

    def flying(self, t, duration_s):
        return self.fly_s <= t < duration_s - 2 * LAND_TIME_S

    def rc(self, t, duration_s):
        sticks = [1500, 1500, 1000, 1500]
        if self.flying(t, duration_s):
            sticks = [1500 + round(150 * math.sin(2 * math.pi * 0.9 * t)),
                      1500 + round(120 * math.sin(2 * math.pi * 0.7 * t)),
                      1400 + round(200 * math.sin(2 * math.pi * 0.5 * t)),
                      1500 + round(100 * math.sin(2 * math.pi * 0.4 * t))]
        arm = 2000 if self.arm_s <= t < duration_s - LAND_TIME_S else 1000
        return struct.pack("<d16H", t, *sticks, arm, *[1000] * 11)

    def state(self, t, duration_s, rng):
        rates = [0.0, 0.0, 0.0]
        accel = [0.0, 0.0, -GRAVITY]
        altitude = 30.0
        if self.flying(t, duration_s):
            rates = [a * math.sin(2 * math.pi * f * t) + rng.gauss(0.0, 0.05)
                     for a, f in ((1.0, 1.1), (0.8, 1.3), (0.5, 0.6))]
            accel = [a + rng.gauss(0.0, 0.5) for a in accel]
            altitude += t - self.fly_s
        return struct.pack("<18d", t, *rates, *accel, *LEVEL_NORTH_QUAT,
                           0.5, 1.0, 0.0,               # velocity, ENU
                           153.0, -27.5, altitude,      # position: lon, lat, alt
                           101325.0)


def burn(stop):
    while not stop.is_set():
        sum(i * i for i in range(10000))


class CpuLoad:
    def __init__(self, count):
        self.stop = multiprocessing.Event()
        self.workers = [multiprocessing.Process(target=burn, args=(self.stop,), daemon=True) for _ in range(count)]

    def __enter__(self):
        for worker in self.workers:
            worker.start()

    def __exit__(self, *_):
        self.stop.set()
        for worker in self.workers:
            worker.join()


def open_socket(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    return sock


def answer(sock, timeout):
    if not select.select([sock], [], [], timeout)[0]:
        return None
    return sock.recv(256)


def blackbox_rates(log):
    """(PID loop rate from the times in the log, loop time that the header gives)."""
    header = dict(re.findall(rb"^H ([^:\n]+):(.*)$", log, re.MULTILINE))
    interval = int(header[b"I interval"])

    def vb(data, pos):
        value = shift = 0
        while True:
            byte = data[pos]
            value |= (byte & 0x7F) << shift
            pos += 1
            shift += 7
            if byte < 0x80 or shift > 28:
                return value, pos

    # An I frame starts with 'I', the loop iteration and the time in us. Each
    # one is a fixed number of iterations after the one before it.
    body = log.rindex(b"\nH ") + 1
    body = log.index(b"\n", body) + 1
    first = last = None
    for match in re.finditer(rb"I", log[body:-16]):
        iteration, pos = vb(log, body + match.end())
        if iteration != (0 if last is None else last[0] + interval):
            continue
        last = (iteration, vb(log, pos)[0])
        first = first or last
    rate = (last[0] - first[0]) * 1e6 / (last[1] - first[1])
    return rate, int(header[b"looptime"]), int(header[b"pid_process_denom"])


def run(binary, script, args, lockstep):
    """One flight. Returns (motor packets, blackbox log, wall time of the flight)."""
    with tempfile.TemporaryDirectory(prefix="sitl_lockstep_") as workdir:
        with open(os.path.join(workdir, "config.txt"), "w") as f:
            f.write(CONFIG.format(denom=args.denom, debug_mode=args.debug_mode))
        subprocess.run([binary, "--config", "config.txt"], cwd=workdir, check=True, timeout=60,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        with open_socket(PWM_PORT) as pwm, open_socket(PWM_RAW_PORT) as raw, out, \
                open(os.path.join(workdir, "sitl.log"), "w+") as log:
            command = [binary] + (["--lockstep"] if lockstep else [])
            sitl = subprocess.Popen(command, cwd=workdir, stdout=log, stderr=log)
            try:
                motors = []     # the packets of both ports, only port 9002 without lockstep
                # The first packet is lost if SITL does not listen yet: repeat it
                # until the answer arrives, then remove the additional answers.
                for _ in range(100):
                    out.sendto(script.packets[0][2], ("127.0.0.1", FDM_PORT))
                    if answer(pwm, 0.1):
                        break
                else:
                    log.seek(0)
                    raise RuntimeError("SITL does not answer:\n" + log.read()[-2000:])
                while answer(pwm, 0.5) or answer(raw, 0):
                    pass

                start = time.monotonic()
                for t, rc, state in script.packets[1:]:
                    if rc:
                        out.sendto(rc, ("127.0.0.1", FDM_PORT if lockstep else RC_PORT))
                    if not lockstep:
                        time.sleep(max(0.0, start + t - time.monotonic()))
                    out.sendto(state, ("127.0.0.1", FDM_PORT))
                    if lockstep:
                        packets = [answer(raw, 10.0), answer(pwm, 10.0)]
                        if None in packets:
                            raise RuntimeError(f"no answer at t={t}")
                        motors += packets
                    else:
                        while packet := answer(pwm, 0):
                            motors.append(packet)
                wall = time.monotonic() - start
            finally:
                sitl.kill()
                sitl.wait()

        logs = sorted(name for name in os.listdir(workdir) if name.endswith(".BFL"))
        if len(logs) != 1:
            raise RuntimeError(f"expected one blackbox log, found {logs}")
        with open(os.path.join(workdir, logs[0]), "rb") as f:
            return motors, f.read(), wall


def check_flight(motors, blackbox):
    if b"End of log" not in blackbox:
        raise RuntimeError("the blackbox log is not complete")
    if len(set(motors)) < 100:
        raise RuntimeError("the motor output does not change: the script did not fly")


def digest(data):
    return hashlib.sha256(data).hexdigest()[:16]


def fly(binary, script, args, lockstep, count):
    results = []
    for i in range(count):
        loaded = args.load > 0 and i % 2 == 1
        with CpuLoad(args.load if loaded else 0):
            motors, blackbox, wall = run(binary, script, args, lockstep)
        check_flight(motors, blackbox)
        results.append((digest(b"".join(motors)), digest(blackbox)))
        rate, looptime, denom = blackbox_rates(blackbox)
        print(f"{'lockstep' if lockstep else 'free'} run {i + 1:2}{' with load' if loaded else '          '}"
              f"  motors {results[-1][0]} ({len(motors) // (2 if lockstep else 1)} answers)  blackbox {results[-1][1]}"
              f"  PID {rate:.1f} Hz (gyro {1e6 / looptime:.0f} Hz / {denom})"
              f"  {script.steps / args.rate / wall:.2f}x real time", flush=True)
        if lockstep and abs(rate * args.denom / GYRO_RATE_HZ - 1) > 1e-3:
            raise RuntimeError(f"the PID loop runs at {rate:.1f} Hz")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--binary", required=True)
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--control-runs", type=int, default=2, help="runs without lockstep, 0 to skip")
    parser.add_argument("--rate", type=int, default=GYRO_RATE_HZ, help="state packets per second")
    parser.add_argument("--denom", type=int, default=1, help="pid_process_denom")
    parser.add_argument("--duration", type=float, default=6.0, help="simulated seconds")
    parser.add_argument("--load", type=int, default=os.cpu_count(), help="load processes in every second run")
    parser.add_argument("--debug-mode", default="PIDLOOP")
    args = parser.parse_args()
    binary = os.path.abspath(args.binary)

    results = fly(binary, Script(args.rate, args.duration), args, True, args.runs)
    if len(set(results)) != 1:
        sys.exit(f"FAIL: {len(set(results))} different results in {len(results)} lockstep runs")
    print(f"PASS: {len(results)} lockstep runs are identical")

    if args.control_runs:
        # The free-running mode cannot follow 8000 packets per second in real time
        args.rate = min(args.rate, 1000)
        args.load = 0
        results = fly(binary, Script(args.rate, args.duration), args, False, args.control_runs)
        for name, values in zip(("motor output", "blackbox"), zip(*results)):
            if len(set(values)) == 1:
                sys.exit(f"FAIL: the control runs without lockstep have the same {name}")
        print(f"PASS: {len(results)} control runs without lockstep are different")


if __name__ == "__main__":
    main()
