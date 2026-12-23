#!/usr/bin/env python3
"""Bench the extraHand STS3215 servos over an FE-URT-1.

Install the FEETECH Python SDK in a separate bench environment:
    python -m pip install ftservo-python-sdk

Use scan and status with torque disabled. Assign IDs with one motor physically
connected. Before exercising a finger, align it straight by hand with torque
off, capture that position with status, and determine its curl direction.
"""
import argparse
from contextlib import contextmanager
import sys
import time

# https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/
ID, MODE, TORQUE_ENABLE, TORQUE_LIMIT, EEPROM_LOCK = 5, 33, 40, 48, 55
POSITION, LOAD, CURRENT = 56, 60, 69
TORQUE_LIMITS = {"crank": 350, "swivel": 150}
MAX_OPEN_TICKS = 68
EXERCISE_TICKS = (23, 45, 68, 0)  # about 2°, 4°, 6°, straight at the crank
MAX_LOAD = 150  # 15% observed PWM duty in an unloaded bench move
MAX_PHASE_CURRENT_MA = 800


def servo_id(value):
    value = int(value)
    if not 0 <= value <= 253:
        raise argparse.ArgumentTypeError("servo ID must be between 0 and 253")
    return value


def finger(value):
    try:
        ident, home, direction = value.split(":")
        parsed = servo_id(ident), int(home), int(direction)
        if not 68 <= parsed[1] <= 4027 or parsed[2] not in (-1, 1):
            raise ValueError
        return parsed
    except (ValueError, argparse.ArgumentTypeError):
        raise argparse.ArgumentTypeError("use ID:STRAIGHT_TICKS:CURL_SIGN (for example 1:2048:-1)") from None


class Bus:
    def __init__(self, sdk, port):
        self.packet = sdk.sms_sts(port)
        self.success = sdk.COMM_SUCCESS

    def expect(self, ident, reply):
        result, status = reply[-2:]
        if result != self.success:
            raise RuntimeError(f"ID {ident}: {self.packet.getTxRxResult(result)}")
        if status:
            raise RuntimeError(f"ID {ident}: servo status 0x{status:02x}")
        return reply[0] if len(reply) == 3 else None

    def scan(self):
        found = {}
        for ident in range(254):
            model, result, status = self.packet.ping(ident)
            if result == self.success:
                found[ident] = (model, status)
        return found

    def read(self, ident, address, size):
        read = self.packet.read1ByteTxRx if size == 1 else self.packet.read2ByteTxRx
        return self.expect(ident, read(ident, address))

    def write(self, ident, address, value, size):
        write = self.packet.write1ByteTxRx if size == 1 else self.packet.write2ByteTxRx
        self.expect(ident, write(ident, address, value))

    def limit(self, ident, role):
        self.write(ident, TORQUE_ENABLE, 0, 1)
        limit = TORQUE_LIMITS[role]
        self.write(ident, TORQUE_LIMIT, limit, 2)
        if self.read(ident, TORQUE_LIMIT, 2) != limit:
            raise RuntimeError(f"ID {ident}: torque limit readback differs from {limit}")

    def sample(self, ident):
        position = self.read(ident, POSITION, 2)
        load = self.read(ident, LOAD, 2)
        current = self.read(ident, CURRENT, 2)
        return position, load & 0x3FF, (current & 0x7FFF) * 6.5

    def report(self, ident):
        position, load, current = self.sample(ident)
        print(f"ID {ident}: position {position} ticks, load {load / 10:.1f}%, phase current {current:.0f} mA")
        return position, load, current

    def assign(self, old, new):
        if old == new or set(self.scan()) != {old}:
            raise RuntimeError("assign requires a single responding motor at OLD and a different NEW ID")
        self.write(old, TORQUE_ENABLE, 0, 1)
        self.write(old, EEPROM_LOCK, 0, 1)
        try:
            # Some firmware replies at the new ID after the write. Verify by
            # reading at the new address before reporting success.
            self.packet.write1ByteTxRx(old, ID, new)
            if self.read(new, ID, 1) != new:
                raise RuntimeError(f"ID {new}: changed ID did not read back")
        except RuntimeError:
            if self.packet.ping(old)[1] == self.success:
                self.write(old, EEPROM_LOCK, 1, 1)
            raise
        finally:
            if self.packet.ping(new)[1] == self.success:
                self.write(new, EEPROM_LOCK, 1, 1)

    def move(self, ident, target):
        self.expect(ident, self.packet.WritePosEx(ident, target, 3, 2))
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            position, load, current = self.sample(ident)
            if load >= MAX_LOAD or current >= MAX_PHASE_CURRENT_MA:
                raise RuntimeError(f"ID {ident}: load or current exceeded the unloaded motion threshold")
            if abs(position - target) <= 3:
                self.report(ident)
                return
            time.sleep(0.04)
        raise RuntimeError(f"ID {ident}: timed out approaching {target} ticks")

    @contextmanager
    def enabled(self, ident, position):
        self.expect(ident, self.packet.WritePosEx(ident, position, 3, 2))
        try:
            self.write(ident, TORQUE_ENABLE, 1, 1)
            yield
        finally:
            self.write(ident, TORQUE_ENABLE, 0, 1)

    def exercise(self, ident, home, curl):
        self.limit(ident, "crank")
        if self.read(ident, MODE, 1) != 0:
            raise RuntimeError(f"ID {ident}: servo must already be in position mode 0")
        initial, _, _ = self.report(ident)
        if not -MAX_OPEN_TICKS <= curl * (initial - home) <= 3:
            raise RuntimeError(f"ID {ident}: place the finger straight or slightly open with torque off")
        with self.enabled(ident, initial):
            self.move(ident, home)
            for offset in EXERCISE_TICKS:
                self.move(ident, home + curl * offset)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="FE-URT-1 serial device")
    parser.add_argument("--baud", type=int, default=1_000_000)
    cmds = parser.add_subparsers(dest="command", required=True)
    cmds.add_parser("scan")
    assign = cmds.add_parser("assign", help="connect exactly one servo before changing its ID")
    assign.add_argument("old", type=servo_id)
    assign.add_argument("new", type=servo_id)
    status = cmds.add_parser("status")
    status.add_argument("ids", type=servo_id, nargs="+")
    limit = cmds.add_parser("limit", help="set and verify torque limits with torque disabled")
    limit.add_argument("role", choices=TORQUE_LIMITS)
    limit.add_argument("ids", type=servo_id, nargs="+")
    exercise = cmds.add_parser("exercise", help="home and step each calibrated crank individually")
    exercise.add_argument("fingers", type=finger, nargs="+")
    args = parser.parse_args()
    try:
        import scservo_sdk as sdk
    except ImportError:
        parser.exit(1, "Install ftservo-python-sdk in the bench Python environment.\n")

    port = sdk.PortHandler(args.port)
    try:
        if not port.openPort() or not port.setBaudRate(args.baud):
            raise RuntimeError(f"Could not open {args.port} at {args.baud} baud")
        bus = Bus(sdk, port)
        if args.command == "scan":
            for ident, (model, status) in bus.scan().items():
                print(f"ID {ident}: model {model}, status 0x{status:02x}")
        elif args.command == "assign":
            bus.assign(args.old, args.new)
            print(f"Verified ID {args.new}")
        elif args.command == "status":
            for ident in args.ids:
                bus.report(ident)
        elif args.command == "limit":
            for ident in args.ids:
                bus.limit(ident, args.role)
                print(f"ID {ident}: torque limit {TORQUE_LIMITS[args.role] / 10:.0f}%")
        elif args.command == "exercise":
            for ident, _, _ in args.fingers:
                bus.limit(ident, "crank")
            for calibration in args.fingers:
                bus.exercise(*calibration)
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f"{exc}\n")
    finally:
        if port.is_open:
            port.closePort()


if __name__ == "__main__":
    sys.exit(main())
