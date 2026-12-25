#!/usr/bin/env python3
"""Test of SITL with the motor driver of the real hardware (target SITL_MOTOR_LINK).

SITL exchanges messages with a motor control program through two message boxes in a
shared file, see src/platform/common/motor_link/av32_if.h. Here a small fake program
takes the other side: it follows the arming handshake, lets the motors follow the
commands, and can stop, restart or send damaged messages.

The first part shows that Betaflight arms with a good motor side, and does not arm if
the motor side is absent, has another version, is not ready, has stopped, has restarted
or sends corrupt messages. Except for the motor side, all these runs are the same.

The second part repeats one flight. All messages, UDP answers, OSD texts and blackbox
logs must be identical, byte for byte. Half of the runs have a CPU load in the background.

Turns: the motor side works between the UDP answer of SITL and the next state packet,
SITL works between the state packet and its answer. The time in the messages is the
timestamp of the state packets in units of 1/200 us.

Usage:
  sitl_motor_link_test.py --binary obj/main/betaflight_SITL_MOTOR_LINK.elf
"""

import argparse
import hashlib
import mmap
import os
import re
import socket
import struct
import subprocess
import sys
import tempfile
import zlib

from sitl_lockstep_test import (CONFIG, FDM_PORT, GYRO_RATE_HZ, PWM_PORT, PWM_RAW_PORT, CpuLoad, Script,
                                answer, blackbox_rates, digest, open_socket)

FILE_SIZE = 4096
COMMAND_OFFSET = 0
STATUS_OFFSET = 1024
IDENT = struct.Struct("<8I")
SLOTS_OFFSET = 40
COMMAND = struct.Struct("<3I4H2I4HhHI")
STATUS = struct.Struct("<3I2H2IHh6H" + "IHhh5H" * 4)
STATUS_SIZE = STATUS.size + 4
MOTOR_VALUES_SIZE = 4 * struct.calcsize("<IHhh5H")

MAGIC = 0x32335641
VERSION = 2
MOTORS = 4
TICKS_PER_S = 200_000_000
FLAG_OUTPUT, FLAG_ARMED = 1, 2
FLAG_STAND = 16
FLAG_REVERSE_SHIFT = 8      # one bit for each motor
REQUEST_NONE, REQUEST_RESTART, REQUEST_SAVE = 0, 1, 2
FAULT_SELFTEST = 8
BUILD = 0x00C0FFEE
WAITING, WRONG_VERSION, NO_APP, DISARMED, READY, ARMED, FAULT = 0, 1, 2, 3, 4, 5, 10
WARN_HEAT, WARN_LAND = 0x08, 0x10
VALUE_SCALE = 16
MIN_THROTTLE = 48

HANDSHAKE_TIME = TICKS_PER_S // 10          # good messages with zeros before "ready"
COMMAND_TIMEOUT = TICKS_PER_S * 220 // 1000
POLE_PAIRS = 7
MAX_RPM = 30000

MSP_STATUS = 101
MSP_MOTOR_TELEMETRY = 139
MSP_DISPLAYPORT = 182
MSP2_SEND_DSHOT_COMMAND = 0x3003
DSHOT_INLINE = 0
SPIN_DIRECTION_1, SPIN_DIRECTION_2, SAVE_SETTINGS = 7, 8, 12
MSP_TCP_PORT = 5761
OSD_TCP_PORT = 5762
DSHOT_TELEM = 1 << 20       # ARMING_DISABLED_DSHOT_TELEM
ARM_SWITCH = 1 << 29        # ARMING_DISABLED_ARM_SWITCH

LINK_CONFIG = CONFIG.format(denom=1, debug_mode="MOTOR_POWER") + "set osd_displayport_device = MSP\nset osd_uart = UART2\naux 1 35 1 1700 2100 0 0\n"
ARM_S = 3.5         # Betaflight waits 3 s for the ESCs before it arms


def check(condition, text):
    if not condition:
        raise AssertionError(text)


class MotorSide:
    """The other end of the link. It knows only the shared file and the time."""

    def __init__(self, memory):
        self.memory = memory
        self.running = False
        self.corrupt = False
        self.stuck = None       # (state, faults) of a motor side that could not start
        self.warnings = self.heat = self.limit_cause = 0
        self.answers_requests = True
        self.request_done = 0
        self.requests = []
        self.limit = 2047 * VALUE_SCALE
        self.rpm = [0.0] * MOTORS
        self.last_command = b""
        self.last_status = b""

    def start(self, epoch, version=VERSION):
        self.epoch = epoch
        self.sequence = 0
        self.state = WAITING
        self.fc_epoch = None
        self.last_sequence = self.last_good = self.zero_since = None
        self.new_challenge()
        self.running = True
        self.memory[STATUS_OFFSET:STATUS_OFFSET + IDENT.size] = IDENT.pack(MAGIC, version, 0, BUILD, epoch, 2, 0, 0)
        self.version = version

    def set_failed_step(self, step):
        struct.pack_into("<I", self.memory, STATUS_OFFSET + IDENT.size - 8, step)

    def new_challenge(self):
        self.challenge = zlib.crc32(struct.pack("<2I", self.epoch, self.sequence)) | 1
        self.zero_since = None

    def read_command(self):
        magic, version, _, _, epoch, *_ = IDENT.unpack_from(self.memory, COMMAND_OFFSET)
        if magic != MAGIC:
            self.state = WAITING
            return None
        if version != self.version:
            self.state = WRONG_VERSION
            return None
        current = struct.unpack_from("<I", self.memory, COMMAND_OFFSET + IDENT.size)[0] & 1
        start = COMMAND_OFFSET + SLOTS_OFFSET + current * COMMAND.size
        raw = self.memory[start:start + COMMAND.size]
        fields = COMMAND.unpack(raw)
        if zlib.crc32(raw[:-4]) != fields[-1] or fields[0] != epoch:
            return None
        self.last_command = raw
        return fields

    def follow(self, now):
        command = self.read_command()
        values = [0] * MOTORS
        if command:
            epoch, sequence, _, flags, _, request, request_id, _, token, *values = command[:13]
            if epoch != self.fc_epoch:
                # A start of Betaflight: an old "armed" must not start a motor
                self.fc_epoch = epoch
                self.request_done = 0
                self.new_challenge()
                self.state = DISARMED
            if request != REQUEST_NONE and request_id != self.request_done and self.answers_requests:
                self.request_done = request_id
                self.requests.append(request)
            if sequence != self.last_sequence:
                self.last_sequence = sequence
                self.last_good = now
            if token != self.challenge or flags & FLAG_ARMED or any(values):
                self.zero_since = None
            elif self.zero_since is None:
                self.zero_since = now
            if self.stuck:
                self.state = self.stuck[0]
            elif self.state == ARMED and not flags & FLAG_ARMED:
                self.state = DISARMED
            elif self.state == READY and flags & FLAG_ARMED and token == self.challenge:
                self.state = ARMED
            elif self.state in (DISARMED, FAULT, NO_APP):
                is_ready = self.zero_since is not None and now - self.zero_since >= HANDSHAKE_TIME
                self.state = READY if is_ready else DISARMED
        if self.last_good is not None and now - self.last_good > COMMAND_TIMEOUT and self.state in (READY, ARMED):
            self.state = DISARMED
            self.new_challenge()

        for i, value in enumerate(values):
            on = self.state == ARMED and value >= MIN_THROTTLE * VALUE_SCALE
            target = MAX_RPM * value / (2047 * VALUE_SCALE) if on else 0.0
            self.rpm[i] += (target - self.rpm[i]) / 200

    def step(self, t):
        if not self.running:
            return
        now = round(t * TICKS_PER_S)
        self.follow(now)

        self.sequence += 1
        fields = [self.epoch, self.sequence, now & 0xFFFFFFFF, self.state, self.stuck[1] if self.stuck else 0, self.challenge,
                  self.last_sequence or 0, 2480, 0, self.limit, self.limit_cause, self.request_done, 0, self.heat,
                  self.warnings]
        for rpm in self.rpm:
            erpm = rpm * POLE_PAIRS
            turning = erpm > 700
            # One rotation has six steps
            fields += [round(TICKS_PER_S * 10 / erpm) if turning else 0, round(erpm / 100) if turning else 0,
                       120, 415, 0, 0, 0, 0, 0]
        raw = STATUS.pack(*fields)
        raw += struct.pack("<I", zlib.crc32(raw))
        self.last_status = raw
        if self.corrupt:
            # Only the motor values, so that nothing except the checksum shows the damage
            damaged = bytearray(raw)
            damaged[-5 - self.sequence % MOTOR_VALUES_SIZE] ^= 1 << self.sequence % 8
            raw = bytes(damaged)

        index = STATUS_OFFSET + IDENT.size
        current = (struct.unpack_from("<I", self.memory, index)[0] & 1) ^ 1
        start = STATUS_OFFSET + SLOTS_OFFSET + current * STATUS_SIZE
        self.memory[start:start + STATUS_SIZE] = raw
        struct.pack_into("<I", self.memory, index, current)


class MspStream:
    """The messages from one serial port of SITL."""

    def __init__(self, port):
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.sock.setblocking(False)
        self.buffer = b""
        self.received = b""

    def send(self, command):
        self.sock.sendall(b"$M<" + bytes([0, command, command]))

    def send_v2(self, command, payload):
        body = struct.pack("<BHH", 0, command, len(payload)) + bytes(payload)
        crc = 0
        for byte in body:
            crc ^= byte
            for _ in range(8):
                crc = (crc << 1 ^ 0xD5 if crc & 0x80 else crc << 1) & 0xFF
        self.sock.sendall(b"$X<" + body + bytes([crc]))

    def messages(self):
        try:
            while data := self.sock.recv(65536):
                self.buffer += data
                self.received += data
        except BlockingIOError:
            pass
        while (start := self.buffer.find(b"$M>")) >= 0 and len(self.buffer) >= start + 6 + self.buffer[start + 3]:
            size, command = self.buffer[start + 3:start + 5]
            payload = self.buffer[start + 5:start + 5 + size]
            # Before the yield: the caller may stop after this message
            self.buffer = self.buffer[start + 6 + size:]
            yield command, payload


class Simulation:
    """SITL, the fake motor side and the clock. The craft does not move."""

    def __init__(self, binary, workdir):
        self.binary = binary
        self.workdir = workdir
        self.sitl = None
        self.step = 0
        self.arm_switch = False
        self.crash_flip_switch = False
        self.throttle = 1000
        self.roll = self.pitch = self.yaw = 1500
        self.script = None
        self.record = hashlib.sha256()
        self.osd = set()        # all texts since the last clear()
        self.screen = {}        # row: {column: character}, as the goggles show it now

        self.configure(LINK_CONFIG)
        path = os.path.join(workdir, "motor_link")
        with open(path, "w+b") as f:
            f.truncate(FILE_SIZE)
            self.memory = mmap.mmap(f.fileno(), FILE_SIZE)
        self.side = MotorSide(self.memory)
        self.pwm = open_socket(PWM_PORT)
        self.raw = open_socket(PWM_RAW_PORT)
        self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def configure(self, text):
        with open(os.path.join(self.workdir, "config.txt"), "w") as f:
            f.write(text)
        config = subprocess.run([self.binary, "--config", "config.txt"], cwd=self.workdir, timeout=60, capture_output=True,
                                text=True)
        check(config.returncode == 0, "SITL does not accept the configuration:\n" + config.stdout[-1000:])

    def close(self):
        self.stop_sitl()
        for item in (self.pwm, self.raw, self.out, self.memory):
            item.close()

    @property
    def t(self):
        return self.step / GYRO_RATE_HZ

    def state(self):
        if self.script:
            return self.script.packets[self.step][2]
        return struct.pack("<18d", self.t, 0, 0, 0, 0, 0, -9.80665, 0.5 ** 0.5, 0, 0, -0.5 ** 0.5,
                           0.5, 1, 0, 153, -27.5, 30, 101325)

    def rc(self):
        if self.script:
            return self.script.packets[self.step][1]
        arm = 2000 if self.arm_switch else 1000
        crash_flip = 2000 if self.crash_flip_switch else 1000
        return struct.pack("<d16H", self.t, self.roll, self.pitch, self.throttle, self.yaw, arm, crash_flip, *[1000] * 10)

    def start_sitl(self):
        with open(os.path.join(self.workdir, "sitl.log"), "a") as log:
            self.sitl = subprocess.Popen([self.binary, "--lockstep", "--motor-link", "motor_link"], cwd=self.workdir,
                                         stdout=log, stderr=log)
        # The first packet is lost if SITL does not listen yet
        for _ in range(100):
            self.out.sendto(self.state(), ("127.0.0.1", FDM_PORT))
            if answer(self.pwm, 0.1):
                break
        else:
            raise RuntimeError("SITL does not answer")
        while answer(self.pwm, 0.5) or answer(self.raw, 0):
            pass
        self.msp = MspStream(MSP_TCP_PORT)
        self.goggles = MspStream(OSD_TCP_PORT)

    def stop_sitl(self):
        if self.sitl:
            self.sitl.kill()
            self.sitl.wait()
            self.msp.sock.close()
            self.goggles.sock.close()
            self.sitl = None

    def advance(self):
        self.step += 1
        self.side.step(self.t)
        if not self.sitl:
            return
        rc = self.rc() if self.step % (GYRO_RATE_HZ // 250) == 0 else None
        if rc:
            self.out.sendto(rc, ("127.0.0.1", FDM_PORT))
        self.out.sendto(self.state(), ("127.0.0.1", FDM_PORT))
        answers = [answer(self.raw, 10), answer(self.pwm, 10)]
        if None in answers:
            raise RuntimeError(f"no answer at t={self.t}, exit code of SITL: {self.sitl.poll()}")
        for part in [self.memory[:]] + answers:
            self.record.update(part)
        for command, payload in self.goggles.messages():
            if command == MSP_DISPLAYPORT and payload[0] == 2:
                self.screen = {}
            if command == MSP_DISPLAYPORT and payload[0] == 3:
                text = payload[4:].decode("ascii", "replace")
                self.osd.add(text.strip())
                self.screen.setdefault(payload[1], {}).update(enumerate(text, payload[2]))

    def run(self, seconds):
        for _ in range(round(seconds * GYRO_RATE_HZ)):
            self.advance()

    def run_to(self, t):
        self.run(t - self.t)

    def command(self):
        """The current message of Betaflight: (is armed, values, epoch, token)."""
        current = struct.unpack_from("<I", self.memory, COMMAND_OFFSET + IDENT.size)[0] & 1
        fields = COMMAND.unpack_from(self.memory, COMMAND_OFFSET + SLOTS_OFFSET + current * COMMAND.size)
        return bool(fields[3] & FLAG_ARMED), fields[9:13], fields[0], fields[8]

    def command_flags(self):
        current = struct.unpack_from("<I", self.memory, COMMAND_OFFSET + IDENT.size)[0] & 1
        return COMMAND.unpack_from(self.memory, COMMAND_OFFSET + SLOTS_OFFSET + current * COMMAND.size)[3]

    def reversed_motors(self):
        return self.command_flags() >> FLAG_REVERSE_SHIFT & 0xF

    def lines(self):
        return ["".join(row.get(i, " ") for i in range(max(row) + 1)) for _, row in sorted(self.screen.items())]

    def stick(self, **position):
        """Moves sticks for a moment. The OSD menu takes this as one key."""
        for name, value in list(position.items()) + [("pause", 0)] + [(name, 1500) for name in position]:
            if name == "pause":
                self.run(0.1)
            else:
                setattr(self, name, value)
        self.run(0.7)

    def select_menu_item(self, name):
        for _ in range(20):
            if any(re.search("> *" + re.escape(name), line) for line in self.lines()):
                self.stick(roll=2000)
                return
            self.stick(pitch=1000)
        raise AssertionError(f"no menu item {name}: {self.lines()}")

    def cli(self, line):
        """Types a line and returns all that comes back in 0.3 s. "#" starts the CLI, "exit noreboot" ends it."""
        start = len(self.msp.received)
        self.msp.sock.sendall(line.encode() + b"\r\n")
        self.run(0.3)
        list(self.msp.messages())
        return self.msp.received[start:].decode("ascii", "replace")

    def is_armed(self):
        return self.command()[0]

    def request(self, command):
        self.msp.send(command)
        for _ in range(GYRO_RATE_HZ // 2):
            self.advance()
            for received, payload in self.msp.messages():
                if received == command:
                    return payload
        raise RuntimeError(f"no MSP reply to {command}")

    def arming_disabled(self):
        payload = self.request(MSP_STATUS)
        return struct.unpack_from("<I", payload, 17 + payload[15])[0]

    def check_arming_disabled(self, expected, name):
        flags = self.arming_disabled()
        check(flags == expected, f"{name}: arming flags {flags:#x}, expected {expected:#x} at t={self.t:.3f}")

    def motor_telemetry(self):
        payload = self.request(MSP_MOTOR_TELEMETRY)
        return [struct.unpack_from("<IHBHHH", payload, 1 + 13 * i) for i in range(payload[0])]

    def expect_refusal(self, name, reason):
        """The motor side must be the only reason, the OSD must name it (not with None), and the arm switch must have no effect."""
        self.check_arming_disabled(DSHOT_TELEM, name)
        self.osd.clear()
        self.arm_switch = True
        self.throttle = 1000
        for _ in range(round(0.5 * GYRO_RATE_HZ)):
            self.advance()
            armed, values, *_ = self.command()
            check(not armed and not any(values), f"{name}: Betaflight armed")
        check(reason is None or reason in self.osd, f"{name}: the OSD does not show {reason!r}: {sorted(self.osd)}")
        self.check_arming_disabled(DSHOT_TELEM | ARM_SWITCH, name)

    def expect_arming(self, name):
        """Switch off, wait for the handshake, switch on."""
        self.arm_switch = False
        self.throttle = 1000
        self.run(0.3)
        check(self.side.state == READY, f"{name}: the motor side is in state {self.side.state}")
        self.check_arming_disabled(0, name)
        self.arm_switch = True
        self.run(0.1)
        check(self.is_armed() and self.side.state == ARMED, f"{name}: Betaflight does not arm")


def good(sim):
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.expect_arming("good")
    check(all(value >= MIN_THROTTLE * VALUE_SCALE for value in sim.command()[1]), "no idle throttle")

    sim.throttle = 1500
    sim.run(0.5)
    for i, (rpm, invalid, celsius, volts, amperes, _) in enumerate(sim.motor_telemetry()):
        check(sim.side.rpm[i] > 5000 and abs(rpm / sim.side.rpm[i] - 1) < 0.01,
              f"motor {i}: {rpm} rpm, expected {sim.side.rpm[i]:.0f}")
        check((invalid, celsius, volts, amperes) == (0, 41, 24, 1), f"motor {i}: telemetry {invalid, celsius, volts, amperes}")

    sim.throttle = 1000
    sim.arm_switch = False
    sim.run(0.1)
    check(not sim.is_armed() and not any(sim.command()[1]) and sim.side.state == DISARMED, "Betaflight does not disarm")


def osd_warnings(sim):
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.expect_arming("OSD warnings")
    check(not any(re.search("HEAT|POWER|LAND", text) for text in sim.osd), f"warning without a reason: {sim.osd}")
    for warnings, heat, limit, text in ((WARN_HEAT, 850, 2047, "HEAT 85%"), (WARN_HEAT, 1000, 1488, "POWER 72%"),
                                        (WARN_LAND, 1000, 600, "HOT LAND NOW")):
        sim.side.warnings, sim.side.heat, sim.side.limit = warnings, heat, limit * VALUE_SCALE
        sim.side.limit_cause = 2 if limit < 2047 else 0
        sim.osd.clear()
        sim.run(2.5)
        check(text in sim.osd, f"the OSD does not show {text!r}: {sorted(sim.osd)}")


def absent(sim):
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.expect_refusal("absent", "NO ESC FIRMWARE")
    sim.side.start(1)
    sim.expect_arming("absent, then started")


def wrong_version(sim):
    sim.side.start(1, VERSION + 1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    check(sim.side.state == WRONG_VERSION, "the motor side accepts the version")
    sim.expect_refusal("wrong version", "FC FW OLD")
    sim.side.start(2)
    sim.expect_arming("wrong version, then updated")


def not_ready(sim):
    """The motor side could not start. MSP, OSD and CLI work and name the reason, and Betaflight does not arm."""
    states = (((FAULT, FAULT_SELFTEST), 1203, "ESC SELF TEST", "ESC SELF TEST, step 12, row 3"),
              ((FAULT, 0), 0, "ESC HUNG: REPOWER", "ESC HUNG: REPOWER"),
              ((NO_APP, 0), 0, "NO ESC FIRMWARE", "NO ESC FIRMWARE"))

    def enter(stuck, step):
        sim.arm_switch = False
        sim.side.stuck = stuck
        sim.side.set_failed_step(step)
        sim.run(0.3)

    # The driver needs the telemetry, so this setting must have no effect
    sim.configure("set dshot_bidir = OFF\n")
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    for stuck, step, reason, _ in states:
        enter(stuck, step)
        sim.expect_refusal(reason, reason)
    enter(None, 0)
    sim.expect_arming("not ready, then ready")
    enter(None, 0)
    sim.cli("#")
    for stuck, step, reason, state in states:
        enter(stuck, step)
        expect_text(sim.cli("motor_link"), f"State: {state}\r\n", f"Faults: {stuck[1]:#06x}")
        expect_text(sim.cli("status"), f"Arming disable flags: CLI {reason}")


def other_protocol(sim):
    """Without a DShot protocol the motor driver does not run. Betaflight must not arm then, even if the motor side is ready."""
    sim.configure("set motor_pwm_protocol = ONESHOT125\n")
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.expect_refusal("other protocol", "NO ESC LINK")
    sim.cli("#")
    expect_text(sim.cli("motor_link"), "Not in use: needs a DSHOT protocol")


def stopped(sim):
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    check(sim.side.state == READY, "the motor side is not ready")
    sim.side.running = False
    sim.run(0.01)
    # The time of the messages wraps after 21.5 s. The old message must not look new then.
    sim.expect_refusal("stopped", "NO ESC LINK")
    sim.arm_switch = False
    stopped_at = sim.t
    while sim.t < stopped_at + 22:
        sim.advance()
        check(not sim.is_armed(), "stopped: Betaflight armed")
        if sim.step % 80 == 0 and sim.t > stopped_at + 20.5:
            check(sim.arming_disabled() & DSHOT_TELEM, "stopped: the old status looks new after the time wrapped")
    sim.side.running = True
    sim.expect_arming("stopped, then continued")


def restarted(sim):
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    old_token = sim.command()[3]
    check(sim.side.state == READY and old_token == sim.side.challenge, "the motor side is not ready")
    sim.side.start(2)
    sim.arm_switch = True
    for _ in range(round(0.5 * GYRO_RATE_HZ)):
        sim.advance()
        check(sim.side.state != ARMED, "restarted: the motor side armed")
        # One gyro loop is needed to see the restart
        if sim.t > ARM_S + 0.001:
            check(not sim.is_armed(), "restarted: Betaflight armed")
    check(sim.command()[3] == sim.side.challenge != old_token, "restarted: old token")
    sim.expect_arming("restarted")


def corrupt(sim):
    sim.side.corrupt = True
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.expect_refusal("corrupt", "NO ESC LINK")
    sim.side.corrupt = False
    sim.expect_arming("corrupt, then good")


def lost_in_flight(sim):
    """The commands go on, because the motor side needs them after a restart. But a new arming needs a new handshake."""
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.expect_arming("lost in flight")
    sim.throttle = 1500
    sim.run(0.2)
    for fault in ("stopped", "corrupt", "restarted"):
        sim.side.running = fault != "stopped"
        sim.side.corrupt = fault == "corrupt"
        if fault == "restarted":
            sim.side.start(7)
        sim.run(0.3)
        armed, values, _, token = sim.command()
        check(armed and all(value > MIN_THROTTLE * VALUE_SCALE for value in values), f"{fault} in flight: no commands")
    check(token != sim.side.challenge and sim.side.state == DISARMED, "an armed craft answered the new challenge")
    sim.arm_switch = False
    sim.throttle = 1000
    sim.side.corrupt = True
    sim.run(0.1)
    sim.expect_refusal("after a loss in flight", None)      # the OSD shows the statistics now
    sim.side.corrupt = False
    sim.expect_arming("after a loss in flight")


def sitl_restarted(sim):
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.expect_arming("SITL restarted")
    _, _, old_epoch, old_token = sim.command()
    sim.stop_sitl()
    # Its last message still says "armed"
    sim.run(0.3)
    check(sim.side.state != ARMED and sim.side.challenge != old_token, "the motor side does not notice the silence")

    start = sim.t
    sim.start_sitl()
    while sim.t < start + ARM_S:
        sim.advance()
        check(sim.side.state != ARMED and not sim.is_armed(), "armed after a restart with the arm switch on")
    check(sim.command()[2] != old_epoch, "SITL has the same epoch after a restart")
    sim.expect_arming("SITL restarted")


def direction(sim):
    """The Configurator sets and saves the direction of motors 2 and 4. Crash flip turns all motors the other way."""
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    check(sim.reversed_motors() == 0, "a motor is reversed by default")
    for motor in (1, 3):
        for command in (SPIN_DIRECTION_2, SAVE_SETTINGS):
            sim.msp.send_v2(MSP2_SEND_DSHOT_COMMAND, [DSHOT_INLINE, motor, 1, command])
            for _ in range(GYRO_RATE_HZ // 2):
                sim.advance()
                check(not any(sim.command()[1]), "a DShot command arrives as a throttle")
    check(sim.reversed_motors() == 0b1010, f"motors {sim.reversed_motors():04b} are reversed")

    sim.stop_sitl()
    sim.run(0.3)
    start = sim.t
    sim.start_sitl()
    sim.run_to(start + ARM_S)
    check(sim.reversed_motors() == 0b1010, "the direction is not saved")

    sim.crash_flip_switch = True
    sim.expect_arming("crash flip")
    check(sim.reversed_motors() == 0b0101, "crash flip does not reverse the motors")
    check(not any(sim.command()[1]), "crash flip runs motors with centred sticks")
    sim.roll = 2000
    sim.run(0.3)
    check(sum(value > 0 for value in sim.command()[1]) == 2, f"crash flip runs motors {sim.command()[1]}")

    sim.roll = 1500
    sim.arm_switch = False
    sim.run(0.1)
    check(sim.reversed_motors() == 0b1010, "the motors stay reversed after crash flip")
    sim.crash_flip_switch = False
    sim.expect_arming("after crash flip")
    check(all(sim.command()[1]) and sim.reversed_motors() == 0b1010, "wrong direction in normal flight")


def expect_text(answer, *texts):
    for text in texts:
        check(text in answer, f"the CLI does not show {text!r}:\n{answer}")


def cli_command(sim):
    """Versions, state and requests of the motor side in the CLI."""
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    sim.cli("#")
    expect_text(sim.cli("motor_link"), "ESC: interface 2, release 0, build 00c0ffee", "State: READY", "Test stand: OFF",
                "Last request: none")

    sim.cli("motor_link save")
    check(sim.side.requests == [REQUEST_SAVE], f"the motor side got the requests {sim.side.requests}")
    expect_text(sim.cli("motor_link"), "Last request: save, done")

    sim.side.answers_requests = False
    expect_text(sim.cli("motor_link save"), "Last request: save, waiting")
    sim.run(1)
    expect_text(sim.cli("motor_link"), "Last request: save, no answer")
    sim.side.answers_requests = True
    sim.run(0.1)
    check(sim.side.requests == [REQUEST_SAVE], "an old request is still in the messages")

    sim.cli("motor_link restart")
    check(sim.side.requests == [REQUEST_SAVE, REQUEST_RESTART], f"the motor side got the requests {sim.side.requests}")

    expect_text(sim.cli("motor_link nonsense"), "PARSING FAILED")


def test_stand(sim):
    """The pilot switches it on in the OSD menu. It is on until the next restart, and the OSD always shows it."""
    sim.configure("set osd_warnings_pos = 0\n")        # hides the warnings
    sim.side.start(1)
    sim.start_sitl()
    sim.run_to(ARM_S)
    check(not sim.command_flags() & FLAG_STAND, "test stand by default")

    sim.throttle = 1500
    sim.stick(yaw=1000, pitch=2000)
    for item in ("FC&FIRMWARE", "TEST STAND"):
        sim.select_menu_item(item)
    check(any("00c0ffee" in line.lower() for line in sim.lines()), f"the menu does not show the version: {sim.lines()}")
    check(any(re.search("TEST STAND +ON", line) for line in sim.lines()), f"the menu does not show the state: {sim.lines()}")
    for item in ("BACK", "SAVE/EXIT", "EXIT"):
        sim.select_menu_item(item)
    sim.osd.clear()
    sim.expect_arming("test stand")
    check(sim.command_flags() & FLAG_STAND, "the messages do not say test stand")
    sim.run(2)
    check("TEST STAND" in sim.osd, f"the OSD does not show the test stand: {sorted(sim.osd)}")
    sim.arm_switch = False
    sim.run(0.1)

    sim.stop_sitl()
    sim.run(0.3)
    start = sim.t
    sim.start_sitl()
    sim.osd.clear()
    sim.run_to(start + ARM_S)
    sim.expect_arming("after the test stand")
    sim.run(2)
    check(not sim.command_flags() & FLAG_STAND, "the test stand flag was saved")
    check("TEST STAND" not in sim.osd, "the OSD shows an old test stand flag")


SCENARIOS = (good, osd_warnings, absent, wrong_version, not_ready, other_protocol, stopped, restarted, corrupt, lost_in_flight,
             sitl_restarted, direction, cli_command, test_stand)


def play(binary, scenario):
    with tempfile.TemporaryDirectory(prefix="sitl_motor_link_") as workdir:
        sim = Simulation(binary, workdir)
        try:
            scenario(sim)
        except Exception:
            with open(os.path.join(workdir, "sitl.log")) as f:
                print(f.read()[-1500:])
            raise
        finally:
            sim.close()
        return sim


def repeat(binary, runs, duration_s, load):
    """The flight of the lockstep test, with events on the motor side."""
    script = Script(GYRO_RATE_HZ, duration_s, ARM_S)
    results = []

    def flight(sim):
        sim.script = script
        sim.side.start(1)
        sim.start_sitl()
        armed = 0
        while sim.step < script.steps - 1:
            t = sim.t
            sim.side.corrupt = 4.5 <= t < 4.55
            sim.side.warnings, sim.side.heat = (WARN_HEAT, 850) if t >= 5.0 else (0, 0)
            sim.side.running = not 5.5 <= t < 5.51
            sim.advance()
            armed += sim.side.state == ARMED
        check(armed > GYRO_RATE_HZ, "the script did not fly")
        check("HEAT 85%" in sim.osd, "no OSD warning")
        sim.osd_bytes = sim.goggles.received
        logs = [name for name in os.listdir(sim.workdir) if name.endswith(".BFL")]
        check(len(logs) == 1, f"expected one blackbox log, found {logs}")
        with open(os.path.join(sim.workdir, logs[0]), "rb") as f:
            sim.blackbox = f.read()
        check(b"End of log" in sim.blackbox and b"eRPM[0]" in sim.blackbox, "the blackbox log is not complete")

    for i in range(runs):
        loaded = load > 0 and i % 2 == 1
        with CpuLoad(load if loaded else 0):
            sim = play(binary, flight)
        results.append((sim.record.hexdigest()[:16], digest(sim.osd_bytes), digest(sim.blackbox)))
        print(f"run {i + 1:2}{' with load' if loaded else '          '}  messages {results[-1][0]}  OSD {results[-1][1]}"
              f"  blackbox {results[-1][2]}  PID {blackbox_rates(sim.blackbox)[0]:.1f} Hz", flush=True)
    check(len(set(results)) == 1, f"{len(set(results))} different results in {runs} runs")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--binary", required=True)
    parser.add_argument("--runs", type=int, default=6, help="runs of the repeated flight")
    parser.add_argument("--duration", type=float, default=7.5, help="simulated seconds of the repeated flight")
    parser.add_argument("--load", type=int, default=os.cpu_count(), help="load processes in every second run")
    parser.add_argument("--only", help="run only this scenario")
    args = parser.parse_args()
    binary = os.path.abspath(args.binary)

    try:
        for scenario in SCENARIOS:
            if args.only in (None, scenario.__name__):
                play(binary, scenario)
                print(f"PASS: {scenario.__name__.replace('_', ' ')}", flush=True)
        if args.runs and not args.only:
            repeat(binary, args.runs, args.duration, args.load)
            print(f"PASS: {args.runs} runs are identical")
    except AssertionError as error:
        sys.exit(f"FAIL: {error}")


if __name__ == "__main__":
    main()
