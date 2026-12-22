# hlk-ld2451
Experiments with the HLK-LD2451 24 GHz FMCW radar module

## Running

Install dependencies with `python -m pip install -r requirements.txt`.
For a wired connection, run `python main.py /dev/ttyUSB0`. The default
baud rate is 115200.

For Bluetooth Low Energy, use the device address reported by your OS:

```sh
python main.py AA:BB:CC:DD:EE:FF
```

The CLI recognizes MAC addresses and CoreBluetooth UUIDs automatically.
On macOS, use the device identifier supplied by CoreBluetooth. Bluetooth
permissions and a working OS BLE adapter are required. The BLE adapter
defaults to service FFF0, notify FFF1 and write FFF2, as used in a
[working LD2451 example](https://forum.arduino.cc/t/using-hlk-ld2451-radar-for-speed-measurment/1328105/85).
The UUID constants are defined in `ble_serial.py`.

BLESerial provides non-blocking `read` and synchronous `write` for the
same driver used by the wired connection. For example

```python
from ble_serial import BLESerial
from ld2451 import LD2451

with BLESerial("AA:BB:CC:DD:EE:FF") as port:
    radar = LD2451(port)
    with radar.configuration():
        print(radar.get_firmware_version())
```

The CLI configures detection settings on startup for both transports.
The Bluetooth connection must be enabled on the module. If notifications
or commands do not work, check the module's GATT layout and Bluetooth
settings using its wired interface or the manufacturer's app.
