#!/usr/bin/env sh
# Disable Wi-Fi and Bluetooth on Meta Quest 3S via adb and verify USB-C Ethernet link.
# Usage: sh hil/scripts/quest3s_disable_rf_and_check.sh

echo "=== Checking adb device ==="
adb devices || exit 1

echo "=== Disabling Wi-Fi and Bluetooth on Quest 3S ==="
adb shell svc wifi disable
adb shell svc bluetooth disable

echo "=== Verifying USB-C Ethernet interface (expected 10.21.81.13) ==="
adb shell ip -4 addr show eth0 || adb shell ip -4 addr
echo "Done. Confirm Wi-Fi and Bluetooth stay OFF before FMS inspection."
