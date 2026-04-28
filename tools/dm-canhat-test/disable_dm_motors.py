#!/usr/bin/env python3
"""Send Damiao/DM motor disable commands over SocketCAN."""

from __future__ import annotations

import argparse
import time

import can


DEFAULT_MOTOR_IDS = ("0x01",)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Disable DM motors over SocketCAN.")
    parser.add_argument("--channel", default="can1", help="SocketCAN channel, e.g. can1.")
    parser.add_argument(
        "--motor-id",
        action="append",
        dest="motor_ids",
        help="Motor slave CAN ID to disable. Repeat for multiple IDs. Default: 0x01.",
    )
    parser.add_argument("--all-cove-ids", action="store_true", help="Disable cove-controls IDs 0x01 through 0x07.")
    parser.add_argument("--repeats", type=int, default=3, help="Disable frame repeats per motor.")
    parser.add_argument("--delay", type=float, default=0.05, help="Delay between frames in seconds.")
    parser.add_argument("--listen", type=float, default=1.0, help="Seconds to print feedback after disabling.")
    return parser.parse_args()


def send_disable(bus: can.BusABC, motor_id: int) -> None:
    msg = can.Message(
        arbitration_id=motor_id,
        data=bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]),
        is_extended_id=False,
    )
    bus.send(msg, timeout=0.25)


def main() -> int:
    args = parse_args()
    if args.all_cove_ids:
        motor_ids = list(range(1, 8))
    else:
        motor_ids = [int(value, 0) for value in (args.motor_ids or DEFAULT_MOTOR_IDS)]

    print(f"Opening {args.channel}")
    bus = can.Bus(interface="socketcan", channel=args.channel, receive_own_messages=False)
    try:
        for _ in range(args.repeats):
            for motor_id in motor_ids:
                send_disable(bus, motor_id)
                print(f"sent disable to 0x{motor_id:02X}")
                time.sleep(args.delay)

        end = time.monotonic() + args.listen
        while time.monotonic() < end:
            msg = bus.recv(timeout=0.1)
            if msg is None:
                continue
            print(
                f"rx id=0x{msg.arbitration_id:X} dlc={msg.dlc} "
                f"data={msg.data.hex(' ')} err={msg.is_error_frame}"
            )
    finally:
        bus.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
