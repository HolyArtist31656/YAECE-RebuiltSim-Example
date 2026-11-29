#!/usr/bin/env sh
# Pre-flight connectivity check across Team 2181 10.21.81.x HIL bench nodes.
# Usage: sh hil/scripts/bench_preflight_check.sh

echo "=== Team 2181 HIL Bench Pre-Flight Ping Check ==="
for pair in \
  "SystemCore:10.21.81.2" \
  "OPi5-Node1-PhotonVision:10.21.81.11" \
  "OPi5-Node2-Synapse:10.21.81.12" \
  "Quest3S-USB-Eth:10.21.81.13"; do
  name="${pair%%:*}"
  ip="${pair#*:}"
  if ping -c 1 -W 1 "$ip" >/dev/null 2>&1; then
    echo "  [OK]   $name ($ip)"
  else
    echo "  [MISS] $name ($ip)"
  fi
done
