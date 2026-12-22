#!/usr/bin/env python3
"""Command-line reader for HLK-LD2451 radar frames."""

import argparse
import sys
import time

import serial

from ld2451 import LD2451


def main() -> None:
    """Print complete radar frames from the selected serial port."""
    parser = argparse.ArgumentParser(description="Read frames from an HLK-LD2451")
    parser.add_argument("port", help="serial port, for example /dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=115200)
    args = parser.parse_args()

    with serial.Serial(args.port, args.baudrate, timeout=0) as port:
        radar = LD2451(port)
        try:
            with radar.configuration():
                firmware = radar.get_firmware_version()
            print(
                f"Radar firmware V{firmware.major >> 8:X}.{firmware.major & 0xFF:02X}."
                f"{firmware.minor:08X} (type 0x{firmware.firmware_type:04X})",
                flush=True,
            )
        except (TimeoutError, RuntimeError) as exc:
            print(f"Reading radar firmware failed: {exc}", file=sys.stderr, flush=True)
            raise
        print("Configuring radar...", flush=True)
        try:
            radar.configure(
                distance_m=100,
                direction=LD2451.Direction.BOTH,
                min_speed_kmh=10,
                delay_s=3,
            )
        except (TimeoutError, RuntimeError) as exc:
            print(f"Radar configuration failed: {exc}", file=sys.stderr, flush=True)
            raise
        print("Radar configuration succeeded", flush=True)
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
                        continue
                now = time.monotonic()
                if now >= next_dot:
                    print(".", end="", flush=True)
                    next_dot = now + 1.0
                time.sleep(0.001)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
