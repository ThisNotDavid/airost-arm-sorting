#!/usr/bin/env bash
set -eu

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="$(mktemp)"
trap 'rm -f "$BIN"' EXIT

for f in radio.c radio.h
do
  cmp "$ROOT/firmware/arm/$f" "$ROOT/firmware/rc/$f"
done

gcc -std=gnu11 -Wall -Wextra -Werror -I "$ROOT/tests/fake_hal" -I "$ROOT/firmware/arm" -I "$ROOT/firmware/rc" \
  "$ROOT/tests/firmware_test.c" "$ROOT/firmware/arm/radio.c" "$ROOT/firmware/arm/joystick.c" "$ROOT/firmware/arm/link.c" "$ROOT/firmware/arm/servo.c" \
  "$ROOT/firmware/rc/rc.c" "$ROOT/firmware/rc/oled.c" -lm -o "$BIN"
"$BIN"
