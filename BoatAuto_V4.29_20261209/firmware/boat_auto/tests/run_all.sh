#!/bin/sh
# Host checks. Run from firmware/boat_auto:  sh tests/run_all.sh
set -e
d=$(mktemp -d)
for src in tests/test_*.cpp; do
  old="-DBOAT_V417_DEFAULTS"   # V4.18: pre-V4.18 tests keep the V4.17 default numbers
  case $(basename "$src") in
    test_turn_test.cpp|test_scan_start.cpp|test_arrival_scan.cpp) old=""; f="" ;;  # V4.18+ defaults, as uploaded
    test_first_wall.cpp)     old=""; f="-DBOAT_SCAN_START=0 -DBOAT_FIRST_WALL_MS=7000" ;;  # dormant V4.19 logic, switched on  # V4.19 logic without the V4.21 scan
    test_field_defaults.cpp) f="-DBOAT_LEFT_TRIM_PCT=5 -DBOAT_START_STRAIGHT_MS=0 -DBOAT_SPEED_BASE=1580 -DBOAT_SPEED_MAX=1590 -DBOAT_BRAKE_MS=2000 -DBOAT_CENTER_DEG=8" ;;  # V4.10 field values
    test_start_straight.cpp|test_fallback.cpp|test_return.cpp) f="" ;; # build as uploaded
    test_pid_hold.cpp)       f="-DBOAT_DEFAULT_CANAL_MM=1180 -DBOAT_LEFT_TRIM_PCT=0 -DBOAT_LEGACY_TUNE=1" ;;
    *)                       f="-DBOAT_CAL_ROTATE=1 -DBOAT_DEFAULT_CANAL_MM=1180 -DBOAT_LEGACY_TUNE=1" ;;  # V4 rotate regression
  esac
  c++ -std=c++17 -O2 $old $f "$src" -o "$d/t" && "$d/t"
done
