# scripts

Stand-alone bench tools, outside the ROS 2 workspace.

| File | What it does |
|---|---|
| `jk_bms.py` | Reads the JK smart BMS over Bluetooth: protocol, background reader, text mode, start-up |
| `jk_bms_gui.py` | Live battery window for `jk_bms.py` (Tkinter) |
| `check_shared_control.py` | Checks follower → obstacle stop with simulated sensors (run from a sourced `ros2_ws`) |

## JK BMS reader

### Setup

```bash
sudo apt install python3-bleak python3-tk    # Raspberry Pi / Ubuntu
pip install bleak                            # Windows
```

### Run

```bash
python3 jk_bms.py                      # live window, finds the BMS by itself
python3 jk_bms.py 28:D4:1E:DC:35:85    # live window, known address (our test BMS)
python3 jk_bms.py --demo               # live window with made-up data, no BMS needed
python3 jk_bms.py --cli                # text in the terminal (works over SSH, no screen)
python3 jk_bms.py --scan               # list nearby Bluetooth devices, JK BMS marked
```

`--cli` also takes an address or `--demo`. Stop it with Ctrl+C.

Before running, switch the BMS on and **close the JK phone app**. The BMS accepts only one
Bluetooth connection, and it stops advertising while one is open.

### The window

- Top: state of charge, pack voltage, current, power, highest temperature, MOSFET, balancer and alarm states.
- Middle: each cell's voltage and its difference from the average.
- Bottom: six charts over the last 1 min / 5 min / 15 min / 1 hour. Hover a chart to read values.
- **Record to CSV** writes the readings in memory (up to one hour), then adds every new reading
  until you press **Stop recording**. Each row is saved at once, so a long test keeps its data.

It reads the BMS once a second and reconnects by itself. Closing the window disconnects from
the BMS. To check this on the Pi, run `bluetoothctl info <address>`; it should say `Connected: no`.

### Notes

- Protocol: JK02 over BLE service FFE0 / characteristic FFE1. Frame offsets follow the
  open-source [aiobmsble](https://github.com/patman15/aiobmsble) Jikong driver; firmware 11 and
  newer uses the JK02_32S layout, older firmware JK02_24S.
- Current is positive when charging and negative when discharging.
- Only one program can own the BMS connection. A future ROS battery node will need the window
  and `--cli` closed.
