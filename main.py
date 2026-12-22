#!/usr/bin/env python3
"""Command-line reader for HLK-LD2451 radar frames."""

import argparse
import re
import sys
import time

import serial

from ble_serial import BLESerial
from ld2451 import LD2451


def is_bluetooth_address(port: str) -> bool:
    """Recognize Bluetooth MAC addresses and CoreBluetooth UUIDs."""
    return bool(
        re.fullmatch(r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}", port)
        or re.fullmatch(r"[0-9a-fA-F]{8}-(?:[0-9a-fA-F]{4}-){3}[0-9a-fA-F]{12}", port),
    )


def main() -> None:
    """Print complete radar frames from the selected serial port."""
    parser = argparse.ArgumentParser(description="Read frames from an HLK-LD2451")
    parser.add_argument("port", help="serial device path or Bluetooth address")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument(
        "--bluetooth",
        action="store_true",
        help="force BLE for other device identifiers",
    )
    args = parser.parse_args()

    bluetooth_address = is_bluetooth_address(args.port)
    connection = (
        BLESerial(args.port.upper() if bluetooth_address else args.port)
        if args.bluetooth or bluetooth_address
        else serial.Serial(args.port, args.baudrate, timeout=0)
    )
    with connection as port:
        radar = LD2451(port)
        with radar.configuration():
            firmware = radar.get_firmware_version()
        print(
            f"Radar firmware V{firmware.major >> 8:X}.{firmware.major & 0xFF:02X}."
            f"{firmware.minor:08X} (model 0x{firmware.model:04X})",
            flush=True,
        )
        updated = radar.configure(
            distance_m=100, direction=LD2451.Direction.BOTH, min_speed_kmh=0, delay_s=0,
        )
        print(
            "Configuration updated" if updated else "Configuration unchanged",
            flush=True,
        )
        next_dot = time.monotonic() + 1.0
        try:
            while True:
                frame = radar.poll()
                if frame is not None:
                    try:
                        decoded = radar.decode_frame(frame)
                    except ValueError as exc:
                        print(f"\nCannot decode frame: {exc}", file=sys.stderr)
                        continue
                    if decoded != "Report: no targets":
                        print(f"\n{decoded}")
                        next_dot = time.monotonic() + 1.0
                now = time.monotonic()
                if now >= next_dot:
                    print(".", end="", flush=True)
                    next_dot = now + 1.0
                time.sleep(0.001)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
