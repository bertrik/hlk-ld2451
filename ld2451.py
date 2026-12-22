"""Serial driver for the HLK-LD2451 radar.

Configure the serial port for 115200 baud, 8N1, and a non-blocking read timeout
(for example ``serial.Serial(port, 115200, timeout=0)``).
"""

from __future__ import annotations

import time
from collections import deque
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from enum import Enum, IntEnum, auto
from typing import Protocol

REPORT_HEADER = bytes.fromhex("F4 F3 F2 F1")
REPORT_FOOTER = bytes.fromhex("F8 F7 F6 F5")
COMMAND_HEADER = bytes.fromhex("FD FC FB FA")
COMMAND_FOOTER = bytes.fromhex("04 03 02 01")


class SerialPort(Protocol):
    """The serial operations required by the driver."""

    def read(self, size: int = 1) -> bytes: ...

    def write(self, data: bytes) -> int: ...


@dataclass(frozen=True)
class DetectionSettings:
    distance_m: int
    direction: LD2451.Direction
    min_speed_kmh: int
    delay_s: int


@dataclass(frozen=True)
class Sensitivity:
    trigger_count: int
    snr_threshold: int


@dataclass(frozen=True)
class FirmwareVersion:
    model: int
    major: int
    minor: int


class LD2451:
    """Frame reader and command sender for an LD2451 serial connection.

    ``poll()`` returns one complete raw frame, or ``None`` if no frame is
    available. ``send_command()`` returns the matching ACK frame, or ``None``
    when it times out. Command values are raw little-endian payload bytes.
    """

    class _ParseState(Enum):
        HEADER = auto()
        LENGTH = auto()
        BODY = auto()

    class Direction(IntEnum):
        AWAY = 0
        APPROACHING = 1
        BOTH = 2

    class Command(IntEnum):
        SET_DETECTION = 0x0002
        SET_SENSITIVITY = 0x0003
        GET_DETECTION = 0x0012
        GET_SENSITIVITY = 0x0013
        GET_FIRMWARE = 0x00A0
        SET_BAUDRATE = 0x00A1
        FACTORY_RESET = 0x00A2
        RESTART = 0x00A3
        END_CONFIGURATION = 0x00FE
        ENABLE_CONFIGURATION = 0x00FF

    BAUDRATES = (9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800)

    def __init__(self, serial_port: SerialPort, *, max_frame_length: int = 4096):
        self.serial = serial_port
        self.max_frame_length = max_frame_length
        self._state = self._ParseState.HEADER
        self._header = b""
        self._frame = bytearray()
        self._expected_size: int | None = None
        self._pending: deque[bytes] = deque()

    @staticmethod
    def build_command(command: int, value: bytes = b"") -> bytes:
        """Build a command frame using the protocol's little-endian fields."""
        if not 0 <= command <= 0xFFFF:
            raise ValueError("command must fit in 16 bits")
        value = bytes(value)
        payload = command.to_bytes(2, "little") + value
        return (
            COMMAND_HEADER
            + len(payload).to_bytes(2, "little")
            + payload
            + COMMAND_FOOTER
        )

    @staticmethod
    def decode_frame(frame: bytes) -> str:
        """Describe a complete report or command ACK in human readable form."""
        if len(frame) < 10:
            raise ValueError("Frame is too short")
        header = frame[:4]
        if header == REPORT_HEADER:
            footer = REPORT_FOOTER
        elif header == COMMAND_HEADER:
            footer = COMMAND_FOOTER
        else:
            raise ValueError("Unknown frame header")
        length = int.from_bytes(frame[4:6], "little")
        if len(frame) != length + 10 or frame[-4:] != footer:
            raise ValueError("Invalid frame length or footer")
        payload = frame[6:-4]

        if header == REPORT_HEADER:
            if not payload:
                return "Report: no targets"
            if len(payload) < 2 or len(payload) != 2 + 5 * payload[0]:
                raise ValueError("Invalid report payload")
            count, alarm = payload[:2]
            if count == 0 and alarm == 0:
                return "Report: no targets"
            parts = [f"Report: {count} target(s), approach alarm={alarm}"]
            for offset in range(2, len(payload), 5):
                angle, distance, direction, speed, snr = payload[offset : offset + 5]
                # Observed modules use 01 for approaching, matching the alarm.
                # The V1.03 protocol examples give the opposite mapping.
                movement = {0: "away", 1: "appr"}.get(
                    direction, f"unknown ({direction})"
                )
                parts.append(
                    f"target {offset // 5 + 1}: angle={angle - 0x80} deg, "
                    f"distance={distance} m, direction={movement}, speed={speed} km/h, snr={snr}"
                )
            return "; ".join(parts)

        if len(payload) < 4:
            raise ValueError("Incomplete command ACK")
        command = int.from_bytes(payload[:2], "little")
        status = int.from_bytes(payload[2:4], "little")
        return (
            f"ACK 0x{command:04X}: status={status}, data={payload[4:].hex(' ').upper()}"
        )

    def _reset_parser(self) -> None:
        self._state = self._ParseState.HEADER
        self._header = b""
        self._frame = bytearray()
        self._expected_size = None

    def _consume(self, byte: int) -> bytes | None:
        """Consume one byte in the frame state machine."""
        headers = (REPORT_HEADER, COMMAND_HEADER)
        match self._state:
            case self._ParseState.HEADER:
                self._header += bytes((byte,))
                if any(header.startswith(self._header) for header in headers):
                    if self._header in headers:
                        self._frame = bytearray(self._header)
                        self._state = self._ParseState.LENGTH
                        self._header = b""
                else:
                    # Keep any suffix that could begin a header (handles overlap).
                    self._header = next(
                        (
                            self._header[-i:]
                            for i in range(min(3, len(self._header)), 0, -1)
                            if any(h.startswith(self._header[-i:]) for h in headers)
                        ),
                        b"",
                    )
                return None

            case self._ParseState.LENGTH:
                self._frame.append(byte)
                if len(self._frame) == 6:
                    payload_length = int.from_bytes(self._frame[4:6], "little")
                    empty_report = (
                        self._frame.startswith(REPORT_HEADER) and payload_length == 0
                    )
                    if (
                        payload_length < 2 and not empty_report
                    ) or payload_length > self.max_frame_length:
                        self._reset_parser()
                        return None
                    self._expected_size = 4 + 2 + payload_length + 4
                    self._state = self._ParseState.BODY
                return None

            case self._ParseState.BODY:
                self._frame.append(byte)
                if len(self._frame) == self._expected_size:
                    frame = bytes(self._frame)
                    footer = (
                        REPORT_FOOTER
                        if frame.startswith(REPORT_HEADER)
                        else COMMAND_FOOTER
                    )
                    self._reset_parser()
                    return frame if frame.endswith(footer) else None
                return None

    def _read_frame(self) -> bytes | None:
        """Read and parse currently available bytes, stopping at one frame."""
        while chunk := self.serial.read(1):
            # print(chunk.hex(" ").upper(), end=" ", flush=True)
            frame = self._consume(chunk[0])
            if frame is not None:
                return frame
        return None

    def poll(self) -> bytes | None:
        """Return the next complete report/command frame, if available."""
        if self._pending:
            return self._pending.popleft()
        return self._read_frame()

    def send_command(
        self,
        command: int,
        value: bytes = b"",
        *,
        timeout: float = 1.0,
    ) -> bytes | None:
        """Send a command and wait up to ``timeout`` seconds for its ACK.

        The ACK command word is the request command ORed with ``0x0100``.
        Unsolicited report frames received during the wait are saved for later
        retrieval by ``poll()``.
        """
        request = self.build_command(command, value)
        self.serial.write(request)
        expected_ack = (command | 0x0100).to_bytes(2, "little")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            frame = self._read_frame()
            if frame is None:
                time.sleep(min(0.001, max(0.0, deadline - time.monotonic())))
                continue
            if frame.startswith(COMMAND_HEADER) and frame[6:8] == expected_ack:
                return frame
            self._pending.append(frame)
        return None

    @staticmethod
    def _check_ack(frame: bytes | None, command: int) -> None:
        if frame is None:
            raise TimeoutError(f"No response to command 0x{command:04X}")
        if int.from_bytes(frame[4:6], "little") < 4:
            raise RuntimeError(f"Incomplete ACK for command 0x{command:04X}")
        status = int.from_bytes(frame[8:10], "little")
        if status != 0:
            raise RuntimeError(f"Command 0x{command:04X} failed with status {status}")

    def _execute(
        self, command: Command, value: bytes = b"", *, timeout: float
    ) -> bytes:
        frame = self.send_command(command, value, timeout=timeout)
        self._check_ack(frame, command)
        assert frame is not None
        return frame[10:-4]

    def enable_configuration(self, *, timeout: float = 1.0) -> bytes:
        """Enter configuration mode and return the protocol information bytes."""
        return self._execute(
            self.Command.ENABLE_CONFIGURATION, b"\x01\x00", timeout=timeout
        )

    def end_configuration(self, *, timeout: float = 1.0) -> None:
        """Leave configuration mode."""
        self._execute(self.Command.END_CONFIGURATION, timeout=timeout)

    @contextmanager
    def configuration(self, *, timeout: float = 1.0) -> Iterator[LD2451]:
        """Enter configuration mode for a group of commands."""
        self.enable_configuration(timeout=timeout)
        try:
            yield self
        finally:
            self.end_configuration(timeout=timeout)

    def set_detection(
        self,
        *,
        distance_m: int,
        direction: Direction,
        min_speed_kmh: int,
        delay_s: int,
        timeout: float = 1.0,
    ) -> None:
        """Set persistent detection parameters in configuration mode."""
        if not 10 <= distance_m <= 100:
            raise ValueError("distance_m must be between 10 and 100")
        direction = self.Direction(direction)
        if not 0 <= min_speed_kmh <= 120:
            raise ValueError("min_speed_kmh must be between 0 and 120")
        if not 0 <= delay_s <= 255:
            raise ValueError("delay_s must be between 0 and 255")
        settings = bytes((distance_m, direction, min_speed_kmh, delay_s))
        self._execute(self.Command.SET_DETECTION, settings, timeout=timeout)

    def get_detection(self, *, timeout: float = 1.0) -> DetectionSettings:
        """Read detection parameters in configuration mode."""
        data = self._execute(self.Command.GET_DETECTION, timeout=timeout)
        if len(data) < 4:
            raise RuntimeError("Incomplete detection settings")
        return DetectionSettings(data[0], self.Direction(data[1]), data[2], data[3])

    def set_sensitivity(
        self, *, trigger_count: int, snr_threshold: int, timeout: float = 1.0
    ) -> None:
        """Set sensitivity in configuration mode. Zero selects the default SNR."""
        if not 1 <= trigger_count <= 10:
            raise ValueError("trigger_count must be between 1 and 10")
        if snr_threshold not in (0, 3, 4, 5, 6, 7, 8):
            raise ValueError("snr_threshold must be 0 or between 3 and 8")
        self._execute(
            self.Command.SET_SENSITIVITY,
            bytes((trigger_count, snr_threshold, 0, 0)),
            timeout=timeout,
        )

    def get_sensitivity(self, *, timeout: float = 1.0) -> Sensitivity:
        """Read sensitivity settings in configuration mode."""
        data = self._execute(self.Command.GET_SENSITIVITY, timeout=timeout)
        if len(data) < 4:
            raise RuntimeError("Incomplete sensitivity settings")
        return Sensitivity(data[0], data[1])

    def get_firmware_version(self, *, timeout: float = 1.0) -> FirmwareVersion:
        """Read the firmware type and version fields in configuration mode."""
        data = self._execute(self.Command.GET_FIRMWARE, timeout=timeout)
        if len(data) < 8:
            raise RuntimeError("Incomplete firmware version")
        return FirmwareVersion(
            int.from_bytes(data[:2], "little"),
            int.from_bytes(data[2:4], "little"),
            int.from_bytes(data[4:8], "little"),
        )

    def set_baudrate(self, baudrate: int, *, timeout: float = 1.0) -> None:
        """Set the persistent baud rate, effective after restarting the radar."""
        if baudrate not in self.BAUDRATES:
            raise ValueError(f"Unsupported baud rate {baudrate}")
        index = self.BAUDRATES.index(baudrate) + 1
        self._execute(
            self.Command.SET_BAUDRATE, index.to_bytes(2, "little"), timeout=timeout
        )

    def factory_reset(self, *, timeout: float = 1.0) -> None:
        """Restore factory settings. Restart the radar to apply them."""
        self._execute(self.Command.FACTORY_RESET, timeout=timeout)

    def restart(self, *, timeout: float = 1.0) -> None:
        """Restart the radar after its ACK. Do not send an end command afterward."""
        self._execute(self.Command.RESTART, timeout=timeout)

    def configure(
        self,
        *,
        distance_m: int,
        direction: Direction,
        min_speed_kmh: int,
        delay_s: int,
        timeout: float = 1.0,
    ) -> bool:
        """Apply detection settings if changed. Return whether they were written."""
        desired = DetectionSettings(
            distance_m, self.Direction(direction), min_speed_kmh, delay_s
        )
        with self.configuration(timeout=timeout):
            if self.get_detection(timeout=timeout) == desired:
                return False
            self.set_detection(
                distance_m=desired.distance_m,
                direction=desired.direction,
                min_speed_kmh=desired.min_speed_kmh,
                delay_s=desired.delay_s,
                timeout=timeout,
            )
        return True
