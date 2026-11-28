#!/usr/bin/env bash
set -eu

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="$(mktemp)"
trap 'rm -f "$BIN"' EXIT

gcc -std=gnu11 -Wall -Wextra -Werror -I "$ROOT/tests/fake_hal" -I "$ROOT/firmware/arm" \
  "$ROOT/tests/firmware_test.c" "$ROOT/firmware/arm/radio.c" "$ROOT/firmware/arm/joystick.c" -lm -o "$BIN"
"$BIN"
