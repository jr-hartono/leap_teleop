# Fix for the Leap Motion Controller freeze

## The problem

The Leap Motion Controller can freeze while it is in use. The IR LEDs stay on, but no frames arrive,
and the Ultraleap Control Panel stops updating. Only unplugging the device and plugging it in again
brings it back.

## The cause

The bug is in the device's firmware (v1.7.0). A USB device answers standard requests for its
descriptors, such as its name. If the device gets one of these requests while it streams video,
it sometimes sends back a corrupted answer. Then its video stream breaks up and it stops responding.
A USB reset from software cannot recover it.

The Ultraleap service asks the device for its name strings about once per second. So in normal use
the device freezes after minutes or hours. Service v6.2.0 sends many more requests, so it freezes
sooner.

We reproduced the freeze on multiple USB ports on multiple computers, with and without a USB hub.
Without video, the same requests never caused a freeze.

## What the fix does

`leapd_fix.so` is a small library that the service loads when it starts. It sees the USB requests
that the service sends to the device:

- The first request for each descriptor goes to the device as usual, and the library keeps the answer.
- After that, the library answers these requests itself, so they no longer reach the device.

The answers do not change while the device is plugged in, so the service gets the same data as before.
All other requests, the video stream and other USB devices are not affected.

## Install

You need service v5.17.1 and `gcc`. From the repository root:

```bash
sudo tools/leapd_fix/install.sh
```

The script builds the library, copies it to `/usr/local/lib/leapd_fix.so`, tells systemd to load it
into the service, and restarts the service.

To check that it works, plug in the device and run:

```bash
journalctl -u ultraleap-hand-tracking-service | grep leapd_fix
```

It shows `loaded`, then one `cached descriptor` line for each descriptor, then a growing count of
requests answered from the cache.

## Remove

```bash
sudo tools/leapd_fix/uninstall.sh
```

## Limits

- The fix is for service v5.17.1. The install script refuses other versions.
- After each plug-in, the first request for each descriptor still goes to the device.
- The service also sends a few other control requests per second, to read camera settings. They
  were never the start of a freeze in our tests, but a much smaller risk may remain.
