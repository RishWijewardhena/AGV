# jk_bms_driver

Reads the JK smart BMS (7S Li-ion pack) over Bluetooth Low Energy.

| Part | What it is |
|---|---|
| `jk_bms_driver/jk_bms.py` | JK02 protocol and `BmsWorker`, a background thread that reads the BMS once a second, reconnects by itself and disconnects cleanly on `stop()`. No ROS. |
| `scripts/bms_monitor.py` | Bench monitor: live window, text mode or Bluetooth scan. No ROS. |
| `scripts/jk_bms_gui.py` | The live window used by `bms_monitor.py` (Tkinter). |

A ROS node publishing `sensor_msgs/BatteryState` is the next step.

The BMS accepts **one** Bluetooth connection, and it stops advertising while one is open.
Close the JK phone app first, and run only one of the monitor or the node at a time.

## Setup

```bash
sudo apt install python3-bleak python3-tk    # Raspberry Pi / Ubuntu (tk only for the window)
pip install bleak                            # Windows, for the bench monitor
```

## Bench monitor

It runs from the source tree, so ROS need not be sourced (it also works on Windows). From `ros2_ws`:

```bash
python3 src/jk_bms_driver/scripts/bms_monitor.py                      # live window, finds the BMS
python3 src/jk_bms_driver/scripts/bms_monitor.py 28:D4:1E:DC:35:85    # known address (our test BMS)
python3 src/jk_bms_driver/scripts/bms_monitor.py --demo               # made-up data, no BMS needed
python3 src/jk_bms_driver/scripts/bms_monitor.py --cli                # text (works over SSH)
python3 src/jk_bms_driver/scripts/bms_monitor.py --scan               # list nearby Bluetooth devices
```

`--cli` also takes an address or `--demo`. Ctrl+C stops it and disconnects.

The window shows state of charge, pack voltage, current, power, temperatures, MOSFET, balancer
and alarm states, each cell's voltage, and six charts over 1 min to 1 hour (hover to read
values). **Record to CSV** writes the readings in memory (up to one hour), then adds every new
reading until **Stop recording**; each row is saved at once. Closing the window disconnects from
the BMS: `bluetoothctl info <address>` should then say `Connected: no`.

## Tests

```bash
source install/setup.bash
python3 -m pytest src/jk_bms_driver/test
```

They need `python3-bleak` installed, but no BMS: the frames are made up (the 32S frame holds a
real reading from the robot) and bleak is replaced by a fake.

## Protocol notes

- JK02 over BLE service FFE0 / characteristic FFE1. Requests: `0x97` device info, `0x96` cell
  info. Replies are 300-byte frames starting `55 AA EB 90`, type in byte 4, sum checksum at the end.
- Offsets follow the open-source [aiobmsble](https://github.com/patman15/aiobmsble) Jikong
  driver. Firmware 11 and newer uses the JK02_32S layout; older firmware (JK02_24S) is shifted
  by 32 bytes.
- Current is positive when charging and negative when discharging (the ROS `BatteryState`
  convention too).
