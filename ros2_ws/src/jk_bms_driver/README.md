# jk_bms_driver

Reads the JK smart BMS (7S Li-ion pack) over Bluetooth Low Energy.

| Part | What it is |
|---|---|
| `jk_bms_driver/driver.py` | ROS 2 node `jk_bms`: `sensor_msgs/BatteryState` and `/diagnostics`. |
| `jk_bms_driver/jk_bms.py` | JK02 protocol and `BmsWorker`, a background thread that reads the BMS once a second, reconnects by itself and disconnects cleanly on `stop()`. No ROS. |
| `scripts/bms_monitor.py` | Bench monitor: live window, text mode or Bluetooth scan. No ROS. |
| `scripts/jk_bms_gui.py` | The live window used by `bms_monitor.py` (Tkinter). |

The BMS accepts **one** Bluetooth connection, and it stops advertising while one is open.
Close the JK phone app first, and run only one of the monitor or the node at a time.

## Node `jk_bms`

`agv_bringup/launch/robot.launch.py` starts it with `config/jk_bms.yaml`, which holds this
robot's BMS address. Another robot needs its own address there (or `params_file:=`). By hand:

```bash
ros2 launch jk_bms_driver jk_bms.launch.py                 # config/jk_bms.yaml
ros2 launch jk_bms_driver jk_bms.launch.py params_file:=/path/to/my.yaml
ros2 run jk_bms_driver jk_bms --ros-args -p demo:=true     # made-up data, no BMS needed
ros2 topic echo /battery
```

| Parameter | Default | Meaning |
|---|---|---|
| `address` | none, required | the BMS's Bluetooth address (`bms_monitor.py --scan` lists it). Fixed per robot, so it never connects to another robot's BMS. |
| `demo` | `false` | made-up readings instead of a BMS (then `address` is not needed) |
| `stale_after` | `5.0` | seconds without a reading before `/diagnostics` turns to ERROR |
| `connect_timeout` | `30.0` | seconds each Bluetooth link attempt may take (bleak's default is 10, too short on the Pi). A timed-out attempt is retried at once, and it keeps trying until it connects. |

**`battery`** (`sensor_msgs/BatteryState`), once a second, only fresh readings, stamped on
arrival (check the stamp's age before trusting it):

| Field | From the BMS |
|---|---|
| `voltage`, `current` | pack voltage; current negative when discharging (JK and ROS agree) |
| `charge`, `design_capacity` | remaining Ah; the capacity set in the BMS. `capacity` is NaN (not measured) |
| `percentage` | state of charge, 0 to 1 |
| `temperature` | hottest cell probe (T1 to T4), NaN if none is fitted; MOSFET temperatures are only in `/diagnostics` |
| `power_supply_status` | charging / discharging above 0.05 A, else full (100 %) or not charging |
| `power_supply_health` | good, or unspecified failure while the BMS reports an alarm code |
| `cell_voltage` | each cell; `serial_number` from the BMS |

**`/diagnostics`**: ERROR with no reading for `stale_after` s (the message says why, e.g. BMS not
found) or while the BMS reports an alarm; WARN when its charge or discharge MOSFET is off; else OK
with voltage and state of charge. Values: every temperature, cell range and spread, MOSFETs,
balancer, alarm code, cycles and health, firmware and serial.

Shutting the node down (Ctrl+C) disconnects from the BMS.

## Setup

```bash
sudo apt install python3-bleak python3-tk    # Raspberry Pi / Ubuntu (tk only for the window)
pip install bleak                            # Windows, for the bench monitor
```

Once per robot, on the Pi: make the BMS a **trusted** device. Without this, BlueZ drops the BMS
as a temporary device as soon as a scan ends, and connecting fails with `Device ... was not found.
It may have been removed from BlueZ when scanning stopped`. `trust` only works while a scan sees
the BMS, so close the phone app and stop the node or monitor first:

```bash
bluetoothctl --timeout 20 scan on &        # scan in the background
sleep 8 && bluetoothctl trust 28:D4:1E:DC:35:85   # "... trust succeeded"
sleep 15 && bluetoothctl info 28:D4:1E:DC:35:85 | grep -E "Name|Trusted"
```

Connecting still takes a while on the Pi, even with a strong signal (RSSI -43 dBm): attempts
timed out after bleak's 10 s on 2026-12-17, hence `connect_timeout` 30 s. Keep USB devices off
the Pi 4's blue USB 3.0 ports, whose noise disturbs 2.4 GHz Bluetooth. The log says how long
each connection took and which step failed:

| Log | Meaning |
|---|---|
| `Connected to <name> after 31 s (attempt 2)` | linked; readings follow every second |
| `connection timed out after 30 s. Retrying now...` | no Bluetooth link within `connect_timeout`: slow link, BMS off, or held by the phone app (a trusted BMS is tried even when it does not advertise) |
| `connected, but the BMS sent no data` | linked, but no reply to a request; the link is closed and tried again |
| `BMS not found` | the scan did not see it advertising |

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
real reading from the robot), and bleak is replaced by a fake for the worker and an end-to-end
node test.

## Protocol notes

- JK02 over BLE service FFE0 / characteristic FFE1. Requests: `0x97` device info, `0x96` cell
  info. Replies are 300-byte frames starting `55 AA EB 90`, type in byte 4, sum checksum at the end.
- Offsets follow the open-source [aiobmsble](https://github.com/patman15/aiobmsble) Jikong
  driver. Firmware 11 and newer uses the JK02_32S layout; older firmware (JK02_24S) is shifted
  by 32 bytes.
- Current is positive when charging and negative when discharging (the ROS `BatteryState`
  convention too).
