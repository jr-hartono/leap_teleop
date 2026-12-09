#!/bin/bash
# Build leapd_fix and load it into the Ultraleap tracking service.
# Usage: sudo tools/leapd_fix/install.sh
set -euo pipefail
cd "$(dirname "$0")"

SERVICE=ultraleap-hand-tracking-service
LIB=/usr/local/lib/leapd_fix.so
DROPIN=/etc/systemd/system/$SERVICE.service.d/leapd-fix.conf

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo: sudo $0" >&2
  exit 1
fi
version=$(dpkg-query -W -f='${Version}' "$SERVICE" 2>/dev/null || true)
if [[ $version != 5.17.1* ]]; then
  echo "This fix is for $SERVICE 5.17.1; found '${version:-not installed}'." >&2
  exit 1
fi
if ! command -v gcc >/dev/null; then
  echo "gcc is missing: sudo apt install gcc" >&2
  exit 1
fi

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
gcc -O2 -Wall -shared -fPIC -o "$tmp/leapd_fix.so" leapd_fix.c -ldl -lpthread
install -m 0644 "$tmp/leapd_fix.so" "$LIB"
mkdir -p "$(dirname "$DROPIN")"
printf '[Service]\nEnvironment=LD_PRELOAD=%s\n' "$LIB" >"$DROPIN"
systemctl daemon-reload
systemctl restart "$SERVICE"

sleep 2
pid=$(systemctl show -p MainPID --value "$SERVICE")
if [[ $pid != 0 ]] && grep -q leapd_fix "/proc/$pid/maps"; then
  echo "Installed: leapd (PID $pid) uses $LIB."
else
  echo "Installed, but leapd is not running with $LIB. Check: journalctl -u $SERVICE" >&2
  exit 1
fi
