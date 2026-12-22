"""Synchronous, non-blocking serial interface over LD2451 BLE GATT."""

from __future__ import annotations

import asyncio
import threading
from types import TracebackType
from typing import Any, Self

SERVICE_UUID = "0000fff0-0000-1000-8000-00805f9b34fb"
NOTIFY_UUID = "0000fff1-0000-1000-8000-00805f9b34fb"
WRITE_UUID = "0000fff2-0000-1000-8000-00805f9b34fb"


class BLESerial:
    """Provide read/write operations compatible with LD2451.

    BLE operations run on a private event loop. Notifications are buffered
    until read. Use as a context manager to connect and release resources.
    """

    def __init__(
        self,
        address: str,
        *,
        timeout: float = 30.0,
    ):
        self.address = address
        self.timeout = timeout
        self._buffer = bytearray()
        self._lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._client: Any = None
        self._write_characteristic: Any = None
        self._disconnected = True

    def _notify(self, _sender: Any, data: bytearray) -> None:
        with self._lock:
            self._buffer.extend(data)

    def _on_disconnect(self, _client: Any) -> None:
        with self._lock:
            self._disconnected = True

    async def _connect(self) -> None:
        from bleak import BleakClient

        self._client = BleakClient(
            self.address,
            disconnected_callback=self._on_disconnect,
            timeout=self.timeout,
        )
        await asyncio.wait_for(self._client.connect(), self.timeout)
        service = self._client.services.get_service(SERVICE_UUID)
        if service is None:
            raise RuntimeError(f"BLE service {SERVICE_UUID} not found")
        notify = service.get_characteristic(NOTIFY_UUID)
        self._write_characteristic = service.get_characteristic(WRITE_UUID)
        if notify is None or self._write_characteristic is None:
            raise RuntimeError("LD2451 BLE characteristics not found")
        with self._lock:
            self._disconnected = False
        await self._client.start_notify(notify, self._notify)

    def _run_loop(self) -> None:
        assert self._loop is not None
        try:
            self._loop.run_forever()
        finally:
            self._loop.close()

    def _run(self, coroutine: Any) -> Any:
        assert self._loop is not None
        return asyncio.run_coroutine_threadsafe(coroutine, self._loop).result()

    def open(self) -> BLESerial:
        """Connect and subscribe to notifications."""
        if self._loop is not None:
            raise RuntimeError("BLE serial port is already open")
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()
        try:
            self._run(self._connect())
        except BaseException:
            self.close()
            raise
        return self

    def close(self) -> None:
        """Disconnect and stop the background event loop."""
        if self._loop is None:
            return
        try:
            if self._client is not None:
                self._run(self._client.disconnect())
        finally:
            self._loop.call_soon_threadsafe(self._loop.stop)
            assert self._thread is not None
            self._thread.join()
            self._loop = None
            self._thread = None
            self._client = None
            self._write_characteristic = None
            with self._lock:
                self._buffer.clear()
                self._disconnected = True

    def read(self, size: int = 1) -> bytes:
        """Read up to size buffered bytes without waiting."""
        if size < 0:
            raise ValueError("size must be nonnegative")
        with self._lock:
            if self._disconnected and not self._buffer:
                raise ConnectionError("BLE serial port is disconnected")
            data = bytes(self._buffer[:size])
            del self._buffer[:size]
            return data

    async def _write(self, data: bytes) -> None:
        characteristic = self._write_characteristic
        response = "write" in characteristic.properties
        if not response and "write-without-response" not in characteristic.properties:
            raise RuntimeError("BLE characteristic does not support writes")
        # A 20-byte payload works with the default ATT MTU.
        for offset in range(0, len(data), 20):
            await self._client.write_gatt_char(
                characteristic, data[offset : offset + 20], response=response
            )

    def write(self, data: bytes) -> int:
        """Write all bytes, splitting them into BLE-sized chunks."""
        with self._lock:
            if self._disconnected:
                raise ConnectionError("BLE serial port is disconnected")
        self._run(self._write(data))
        return len(data)

    def __enter__(self) -> Self:
        return self.open()

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()
