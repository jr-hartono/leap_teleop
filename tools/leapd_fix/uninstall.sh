#!/bin/bash
# Remove leapd_fix from the Ultraleap tracking service.
# Usage: sudo tools/leapd_fix/uninstall.sh
set -euo pipefail

SERVICE=ultraleap-hand-tracking-service
LIB=/usr/local/lib/leapd_fix.so
DROPIN=/etc/systemd/system/$SERVICE.service.d/leapd-fix.conf

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo: sudo $0" >&2
  exit 1
fi

rm -f "$DROPIN"
rmdir --ignore-fail-on-non-empty "$(dirname "$DROPIN")" 2>/dev/null || true
systemctl daemon-reload
systemctl restart "$SERVICE"
rm -f "$LIB"
echo "Removed. leapd runs without the fix."
