#!/usr/bin/env sh
# Run Waypoint C JMH -prof gc benchmarks comparing G1GC vs. ZGC with JEP 519
# (-XX:+UseCompactObjectHeaders) on ARM64 Linux (OPi5 Pro / SystemCore CM5) or desktop.
# Optionally attaches async-profiler 4.6 if ASYNC_PROFILER_LIB is set.
#
# Usage:
#   sh hil/scripts/profile_arm64_systemcore.sh

echo "=== 1. G1GC + JEP 519 (-XX:+UseCompactObjectHeaders, -Xmx256m) ==="
./gradlew runWaypointCBenchmarksG1 --no-daemon

echo ""
echo "=== 2. ZGC + JEP 519 (-XX:+UseCompactObjectHeaders, -Xmx256m) ==="
./gradlew runWaypointCBenchmarksZgc --no-daemon

if [ -n "${ASYNC_PROFILER_LIB:-}" ] && [ -f "$ASYNC_PROFILER_LIB" ]; then
  echo ""
  echo "=== 3. async-profiler 4.6 detected at $ASYNC_PROFILER_LIB ==="
  echo "Attach example: java -agentpath:${ASYNC_PROFILER_LIB}=start,event=cpu,alloc,file=waypoint_c_flamegraph.html ..."
fi
