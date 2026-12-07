#!/usr/bin/env bash
# Install exo-can1.service so can1 comes up at boot with bitrate 1000000,
# sjw 2 and restart-ms 100. Safe to run again: it changes only what differs
# and prints each change.
#
# Run on the Pi: sudo ~/embedded_2026/src/pi/deploy/install-can1.sh
# It may take can1 down and back up, so never run it during a powered run.
set -euo pipefail

# Unit file shipped next to this script, and where systemd loads it from
UNIT=exo-can1.service
SRC="$(cd "$(dirname "$0")" && pwd)/$UNIT"
DEST="/etc/systemd/system/$UNIT"

# Return 0 when `ip -details link show can1` output matches the unit
settings_ok() {
    printf '%s\n' "$1" | grep -Eq '<([^>]*,)?UP(,[^>]*)?>' \
        && printf '%s\n' "$1" | grep -Eq 'restart-ms 100( |$)' \
        && printf '%s\n' "$1" | grep -Eq 'bitrate 1000000( |$)' \
        && printf '%s\n' "$1" | grep -Eq '(^|[[:space:]])sjw 2( |$)'
}

if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo." >&2
    exit 1
fi

changed=0

if cmp -s "$SRC" "$DEST"; then
    echo "unchanged: $DEST"
else
    install -m 644 "$SRC" "$DEST"
    systemctl daemon-reload
    echo "installed: $DEST"
    changed=1
fi

if [ "$changed" -eq 0 ] && systemctl is-enabled --quiet "$UNIT"; then
    echo "unchanged: $UNIT is enabled"
else
    systemctl reenable --quiet "$UNIT"
    echo "enabled: $UNIT (runs whenever can1 appears, including at boot)"
fi

if ! ip link show can1 > /dev/null 2>&1; then
    echo "can1 not found: check the CAN HAT overlay in /boot/firmware/config.txt." >&2
    echo "The unit will bring can1 up when it appears." >&2
    exit 1
fi

if [ "$changed" -eq 0 ] && systemctl is-active --quiet "$UNIT" \
        && settings_ok "$(ip -details link show can1)"; then
    echo "unchanged: can1 is up with bitrate 1000000, sjw 2, restart-ms 100"
else
    systemctl restart "$UNIT"
    echo "restarted: $UNIT (can1 went down and back up)"
fi

echo
ip -details link show can1

if ! settings_ok "$(ip -details link show can1)"; then
    echo "can1 does not match the unit; see: systemctl status $UNIT" >&2
    exit 1
fi
