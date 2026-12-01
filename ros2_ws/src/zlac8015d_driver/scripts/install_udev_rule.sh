#!/usr/bin/env bash
# Give the ZLAC8015D's USB-RS485 adapter the stable name /dev/zlac.
# Run it on each computer (laptop and Pi) with only the motor adapter plugged in:
#
#   sudo ./install_udev_rule.sh                 # adapter on /dev/ttyACM0
#   sudo ./install_udev_rule.sh /dev/ttyACM1    # or name its current port
#
# It checks that the port is the expected adapter (WCH CH343, 1a86:55d3), reads its serial
# number and writes a rule that matches this adapter only, wherever it is plugged in.
set -euo pipefail

PORT="${1:-/dev/ttyACM0}"
VENDOR=1a86        # WCH
PRODUCT=55d3       # CH343 / CH9102 USB serial
RULE_FILE=/etc/udev/rules.d/99-zlac8015d.rules

if [[ ! -e "$PORT" ]]; then
    echo "error: $PORT does not exist. Plug in the motor adapter (ls /dev/ttyACM* /dev/ttyUSB*)." >&2
    exit 1
fi

property() {
    udevadm info --query=property --name="$PORT" | sed -n "s/^$1=//p"
}
vendor=$(property ID_VENDOR_ID)
product=$(property ID_MODEL_ID)
serial=$(property ID_SERIAL_SHORT)

if [[ "$vendor:$product" != "$VENDOR:$PRODUCT" ]]; then
    echo "error: $PORT is $vendor:$product, not the motor adapter ($VENDOR:$PRODUCT)." >&2
    echo "       Pass the right port, or update VENDOR/PRODUCT if the adapter was replaced." >&2
    exit 1
fi
if [[ -z "$serial" ]]; then
    echo "error: the adapter on $PORT reports no serial number, so it cannot be told apart" >&2
    echo "       from another adapter of the same model." >&2
    exit 1
fi

rule="SUBSYSTEM==\"tty\", ATTRS{idVendor}==\"$VENDOR\", ATTRS{idProduct}==\"$PRODUCT\", ATTRS{serial}==\"$serial\", SYMLINK+=\"zlac\""
echo "Motor adapter on $PORT: $vendor:$product, serial $serial"
echo "Rule: $rule"

if [[ $EUID -ne 0 ]]; then
    echo "error: run with sudo to install the rule in $RULE_FILE." >&2
    exit 1
fi

echo "# ZLAC8015D motor driver's USB-RS485 adapter -> /dev/zlac (install_udev_rule.sh)" > "$RULE_FILE"
echo "$rule" >> "$RULE_FILE"
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=add
udevadm settle

if [[ "$(readlink -f /dev/zlac)" == "$(readlink -f "$PORT")" ]]; then
    echo "OK: /dev/zlac -> $(readlink -f /dev/zlac)"
else
    echo "error: /dev/zlac was not created. Unplug and replug the adapter, then check: ls -l /dev/zlac" >&2
    exit 1
fi

user="${SUDO_USER:-$USER}"
if ! id -nG "$user" | grep -qw dialout; then
    echo "note: $user is not in the dialout group, so the driver cannot open the port."
    echo "      Run: sudo usermod -aG dialout $user   then log out and back in."
fi
