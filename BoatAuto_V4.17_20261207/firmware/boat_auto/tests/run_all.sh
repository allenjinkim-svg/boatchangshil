#!/bin/sh
# Host checks. Run from firmware/boat_auto:  sh tests/run_all.sh
set -e
d=$(mktemp -d)
for src in tests/test_*.cpp; do
  case $(basename "$src") in
    test_field_defaults.cpp) f="-DBOAT_LEFT_TRIM_PCT=5 -DBOAT_START_STRAIGHT_MS=0 -DBOAT_SPEED_BASE=1580 -DBOAT_SPEED_MAX=1590 -DBOAT_BRAKE_MS=2000 -DBOAT_CENTER_DEG=8" ;;  # V4.10 field values
    test_start_straight.cpp|test_fallback.cpp|test_return.cpp) f="" ;; # build as uploaded
    test_pid_hold.cpp)       f="-DBOAT_DEFAULT_CANAL_MM=1180 -DBOAT_LEFT_TRIM_PCT=0 -DBOAT_LEGACY_TUNE=1" ;;
    *)                       f="-DBOAT_CAL_ROTATE=1 -DBOAT_DEFAULT_CANAL_MM=1180 -DBOAT_LEGACY_TUNE=1" ;;  # V4 rotate regression
  esac
  c++ -std=c++17 -O2 $f "$src" -o "$d/t" && "$d/t"
done
