#!/usr/bin/env python3
"""Minimal Damiao/DM motor bring-up over SocketCAN.

This uses the same DM CAN payloads and feedback decoding as cove-controls'
damiao_driver, but sends them directly through Linux SocketCAN instead of the
serial USB-CAN adapter framing.
"""

from __future__ import annotations

import argparse
import dataclasses
import signal
import sys
import time
from typing import Iterable

import can


CONTROL_MODES = {
    "mit": 1,
    "pos_vel": 2,
    "velocity": 3,
    "pos_force": 4,
}

LIMITS = {
    "DM4310": (12.5, 30.0, 10.0),
    "DM4310_48V": (12.5, 50.0, 10.0),
    "DM4340": (12.5, 8.0, 28.0),
    "DM4340_48V": (12.5, 10.0, 28.0),
    "DM6006": (12.5, 45.0, 20.0),
    "DM8006": (12.5, 45.0, 40.0),
    "DM8009": (12.5, 45.0, 54.0),
    "DM10010L": (12.5, 25.0, 200.0),
    "DM10010": (12.5, 20.0, 200.0),
    "DMH3510": (12.5, 280.0, 1.0),
    "DMH6215": (12.5, 45.0, 10.0),
    "DMG6220": (12.5, 45.0, 10.0),
}

DEFAULT_MOTORS = (
    "revolute_7_0:DM10010:0x01:0x11",
    "revolute_6_0:DM4340:0x02:0x12",
    "revolute_1_0:DM10010:0x03:0x13",
    "revolute_2_0:DM4340:0x04:0x14",
    "revolute_5_0:DM10010:0x05:0x15",
    "revolute_4_0:DM4340:0x06:0x16",
    "revolute_3_0:DM10010:0x07:0x17",
)


@dataclasses.dataclass(frozen=True)
class Motor:
    name: str
    motor_type: str
    slave_id: int
    master_id: int

    @property
    def limits(self) -> tuple[float, float, float]:
        return LIMITS[self.motor_type]


def parse_motor_spec(spec: str) -> Motor:
    parts = [part.strip() for part in spec.split(":")]
    if len(parts) != 4:
        raise ValueError(f"invalid motor spec {spec!r}; expected name:type:slave_id:master_id")
    name, motor_type, slave_id, master_id = parts
    if motor_type not in LIMITS:
        raise ValueError(f"unknown motor type {motor_type!r}")
    return Motor(name, motor_type, int(slave_id, 0), int(master_id, 0))


def uint_to_float(value: int, min_value: float, max_value: float, bits: int) -> float:
    span = max_value - min_value
    return float(value) * span / float((1 << bits) - 1) + min_value


def decode_feedback(msg: can.Message, motor_by_id: dict[int, Motor]) -> tuple[Motor, float, float, float] | None:
    motor = motor_by_id.get(msg.arbitration_id)
    if motor is None and msg.arbitration_id == 0x00 and len(msg.data) >= 1:
        motor = motor_by_id.get(msg.data[0] & 0x0F)
    if motor is None or len(msg.data) < 6:
        return None

    q_max, dq_max, tau_max = motor.limits
    q_uint = (msg.data[1] << 8) | msg.data[2]
    dq_uint = (msg.data[3] << 4) | (msg.data[4] >> 4)
    tau_uint = ((msg.data[4] & 0x0F) << 8) | msg.data[5]

    q = uint_to_float(q_uint, -q_max, q_max, 16)
    dq = uint_to_float(dq_uint, -dq_max, dq_max, 12)
    tau = uint_to_float(tau_uint, -tau_max, tau_max, 12)
    return motor, q, dq, tau


def send_frame(bus: can.BusABC, arbitration_id: int, data: Iterable[int]) -> None:
    msg = can.Message(
        arbitration_id=arbitration_id,
        data=bytes(data),
        is_extended_id=False,
    )
    bus.send(msg, timeout=0.25)


def send_control_cmd(bus: can.BusABC, motor: Motor, cmd: int) -> None:
    send_frame(bus, motor.slave_id, [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd])


def send_refresh(bus: can.BusABC, motor: Motor) -> None:
    send_frame(bus, 0x7FF, [motor.slave_id & 0xFF, (motor.slave_id >> 8) & 0xFF, 0xCC, 0, 0, 0, 0, 0])


def send_mode(bus: can.BusABC, motor: Motor, mode: int) -> None:
    send_frame(bus, 0x7FF, [motor.slave_id & 0xFF, (motor.slave_id >> 8) & 0xFF, 0x55, 10, mode, 0, 0, 0])


def drain(bus: can.BusABC, seconds: float = 0.05) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if bus.recv(timeout=0.001) is None:
            return


def collect_feedback(
    bus: can.BusABC,
    channel: str,
    motors: list[Motor],
    duration: float,
    refresh_hz: float,
    motor_by_id: dict[int, Motor],
    raw: bool,
) -> dict[int, tuple[Motor, float, float, float]]:
    seen: dict[int, tuple[Motor, float, float, float]] = {}
    next_refresh = 0.0
    refresh_period = 1.0 / refresh_hz
    end = time.monotonic() + duration

    while time.monotonic() < end:
        now = time.monotonic()
        if now >= next_refresh:
            for motor in motors:
                send_refresh(bus, motor)
                time.sleep(0.002)
            next_refresh = now + refresh_period

        msg = bus.recv(timeout=0.02)
        if msg is None:
            continue

        if raw:
            print(
                f"{channel} raw id=0x{msg.arbitration_id:X} dlc={msg.dlc} "
                f"data={msg.data.hex(' ')} err={msg.is_error_frame} "
                f"remote={msg.is_remote_frame} ext={msg.is_extended_id}"
            )

        decoded = decode_feedback(msg, motor_by_id)
        if decoded is None:
            print(f"{channel} raw id=0x{msg.arbitration_id:X} data={msg.data.hex(' ')}")
            continue

        motor, q, dq, tau = decoded
        seen[motor.slave_id] = decoded
        print(
            f"{channel} {motor.name:12s} slave=0x{motor.slave_id:02X} "
            f"fb_id=0x{msg.arbitration_id:02X} pos={q: .4f} rad "
            f"vel={dq: .4f} rad/s tau={tau: .4f} Nm"
        )

    return seen


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Enable DM motors and read feedback over SocketCAN.")
    parser.add_argument("--channel", default="can0", help="SocketCAN channel to use, e.g. can0 or can1.")
    parser.add_argument("--both", action="store_true", help="Try can0 and can1.")
    parser.add_argument("--duration", type=float, default=3.0, help="Feedback read duration per channel.")
    parser.add_argument("--refresh-hz", type=float, default=20.0, help="Status refresh request rate.")
    parser.add_argument("--enable", action="store_true", help="Send DM enable command before reading feedback.")
    parser.add_argument("--disable-on-exit", action="store_true", help="Disable motors before exiting.")
    parser.add_argument("--raw", action="store_true", help="Print raw CAN frames before decoding.")
    parser.add_argument(
        "--mode",
        choices=("none", *CONTROL_MODES.keys()),
        default="none",
        help="Optionally write DM control mode before enabling.",
    )
    parser.add_argument(
        "--motor",
        action="append",
        dest="motors",
        help="Motor spec name:type:slave_id:master_id. Repeat for multiple motors.",
    )
    return parser


def run_channel(channel: str, motors: list[Motor], args: argparse.Namespace) -> dict[int, tuple[Motor, float, float, float]]:
    motor_by_id = {motor.slave_id: motor for motor in motors}
    motor_by_id.update({motor.master_id: motor for motor in motors if motor.master_id != 0})

    print(f"\nOpening {channel}")
    bus = can.Bus(interface="socketcan", channel=channel, receive_own_messages=False)
    try:
        drain(bus)
        if args.mode != "none":
            print(f"{channel}: writing mode {args.mode}")
            for motor in motors:
                send_mode(bus, motor, CONTROL_MODES[args.mode])
                time.sleep(0.01)

        if args.enable:
            print(f"{channel}: enabling {len(motors)} motor(s)")
            for motor in motors:
                send_control_cmd(bus, motor, 0xFC)
                time.sleep(0.1)

        seen = collect_feedback(bus, channel, motors, args.duration, args.refresh_hz, motor_by_id, args.raw)
        print(f"{channel}: decoded feedback from {len(seen)}/{len(motors)} configured motor(s)")
        return seen
    finally:
        if args.disable_on_exit:
            print(f"{channel}: disabling motors")
            for motor in motors:
                try:
                    send_control_cmd(bus, motor, 0xFD)
                    time.sleep(0.05)
                except can.CanError as exc:
                    print(f"{channel}: disable failed for 0x{motor.slave_id:02X}: {exc}", file=sys.stderr)
        bus.shutdown()


def main() -> int:
    args = build_arg_parser().parse_args()
    motor_specs = args.motors if args.motors else list(DEFAULT_MOTORS)
    motors = [parse_motor_spec(spec) for spec in motor_specs]
    channels = ["can0", "can1"] if args.both else [args.channel]

    stop_requested = False

    def _handle_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    any_seen = False
    for channel in channels:
        if stop_requested:
            break
        try:
            seen = run_channel(channel, motors, args)
            any_seen = any_seen or bool(seen)
        except can.CanError as exc:
            print(f"{channel}: CAN error: {exc}", file=sys.stderr)
        except OSError as exc:
            print(f"{channel}: OS error: {exc}", file=sys.stderr)

    return 0 if any_seen else 1


if __name__ == "__main__":
    raise SystemExit(main())
