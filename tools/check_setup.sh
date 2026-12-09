#!/usr/bin/env bash
# Check that this machine can run leap_teleop. Run after sourcing your workspace.
# Usage: tools/check_setup.sh [--demo]

failures=0
if [ -t 1 ]; then green=$'\e[32m' red=$'\e[31m' reset=$'\e[0m'; fi
pass() { printf '  %sok%s    %s\n' "$green" "$reset" "$1"; }
fail() { printf '  %sFAIL%s  %s\n        fix: %s\n' "$red" "$reset" "$1" "$2"; failures=$((failures + 1)); }
check() { local label=$1 fix=$2; shift 2; if "$@" >/dev/null 2>&1; then pass "$label"; else fail "$label" "$fix"; fi; }

has_package() { ros2 pkg prefix "$1"; }
service_version() { dpkg-query -W -f='${Version}' ultraleap-hand-tracking-service 2>/dev/null; }
leap_port_open() { ss -ltn | grep -q '127.0.0.1:12345 '; }
leap_on_usb() { lsusb -d f182: | grep -q .; }
driver_built() { ros2 pkg executables leap_teleop_core | grep -q leap_driver; }
driver_links_leapc() {
  local libs
  libs=$(ldd "$(ros2 pkg prefix leap_teleop_core)/lib/leap_teleop_core/leap_driver") || return 1
  grep -q 'libLeapC.* => /' <<<"$libs" && ! grep -q 'not found' <<<"$libs"
}
# The freeze fix is in the service's environment and was installed before the service started.
leapd_fix_loaded() {
  local lib=/usr/local/lib/leapd_fix.so started
  [ -f "$lib" ] || return 1
  systemctl show -p Environment --value ultraleap-hand-tracking-service | grep -q "LD_PRELOAD=$lib" || return 1
  started=$(systemctl show -p ActiveEnterTimestamp --value ultraleap-hand-tracking-service)
  [ -n "$started" ] && [ "$(date -d "$started" +%s)" -ge "$(stat -c %Y "$lib")" ]
}
keyboard_readable() {
  local dev
  for dev in /dev/input/by-id/*-event-kbd; do [ -r "$dev" ] && return 0; done
  return 1
}

echo "ROS"
check "ROS 2 Jazzy sourced" "source /opt/ros/jazzy/setup.bash" test "$ROS_DISTRO" = jazzy
check "leap_teleop workspace sourced" "source ./install/setup.bash" has_package leap_teleop_core

echo "Ultraleap"
version=$(service_version)
if [ -z "$version" ]; then
  fail "Hand Tracking Service installed" "install v5.17.1, see Install in README.md"
elif [[ $version == 6.2.0* ]]; then
  fail "Hand Tracking Service is not v6.2.0 (installed: $version)" \
    "v6.2.0 drops the device after a few minutes; install v5.17.1, see Install in README.md"
else
  pass "Hand Tracking Service installed (version: $version)"
fi
check "service running" "sudo systemctl restart ultraleap-hand-tracking-service" \
  systemctl is-active --quiet ultraleap-hand-tracking-service
if [[ $version == 5.17.1* ]]; then
  check "freeze fix loaded in the service" "sudo $(dirname "$0")/leapd_fix/install.sh" leapd_fix_loaded
fi
check "service listening on 127.0.0.1:12345" \
  "sudo systemctl restart ultraleap-hand-tracking-service" leap_port_open
check "Leap Motion Controller on USB" "plug it in" leap_on_usb
if has_package leap_teleop_core >/dev/null 2>&1; then
  check "leap_driver built" \
    "rebuild after installing the service: colcon build --cmake-clean-cache" driver_built
  check "leap_driver links the installed LeapC" \
    "rebuild after changing the service version: colcon build --cmake-clean-cache" driver_links_leapc
else
  echo "  skip  leap_driver built (source the workspace first)"
fi

echo "Deadman key"
check "a keyboard under /dev/input is readable" \
  "sudo usermod -aG input \$USER, then log out and back in" keyboard_readable

if [ "$1" = "--demo" ]; then
  echo "Demo"
  demos="$(dirname "$0")/../leap_teleop_demos"
  check "leap_teleop_demos dependencies installed" \
    "rosdep install --from-paths $demos --ignore-src -y" \
    rosdep check --from-paths "$demos" --ignore-src
  check "leap_teleop_demos built" "colcon build" has_package leap_teleop_demos
fi

echo
if [ "$failures" -eq 0 ]; then echo "All checks passed."; else echo "$failures check(s) failed."; fi
exit $((failures > 0))
