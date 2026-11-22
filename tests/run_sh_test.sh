#!/usr/bin/env bash
# Tests docker/run.sh without Docker or a display.
# Fake docker and xhost commands log their arguments, then each case checks the log.
# Run from anywhere: tests/run_sh_test.sh
set -u

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
FAKE_DIR="$(mktemp -d)"
export FAKE_DIR
trap 'rm -rf "$FAKE_DIR"' EXIT
failures=0

# Fake docker: "ps" lists airost while the running marker exists, "rm" removes it.
# Every other call succeeds, so "image inspect" says the image is already built.
cat > "$FAKE_DIR/docker" <<'EOF'
#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_DIR/log"
if [ "$1" = ps ]
then
  if [ -e "$FAKE_DIR/running" ]
  then
    echo airost
  fi
elif [ "$1" = rm ]
then
  rm -f "$FAKE_DIR/running"
fi
exit 0
EOF

cat > "$FAKE_DIR/xhost" <<'EOF'
#!/usr/bin/env bash
echo "xhost $*" >> "$FAKE_DIR/log"
EOF
chmod +x "$FAKE_DIR/docker" "$FAKE_DIR/xhost"

# run_case <running|stopped> [run.sh args...]
run_case() {
  rm -f "$FAKE_DIR/running"
  : > "$FAKE_DIR/log"
  if [ "$1" = running ]
  then
    touch "$FAKE_DIR/running"
  fi
  shift
  PATH="$FAKE_DIR:$PATH" bash "$ROOT/docker/run.sh" "$@" </dev/null >/dev/null 2>&1
}

# The docker sub-commands that matter, in call order, e.g. "build rm run"
order() {
  grep -oE '^docker (build|rm|run|exec)' "$FAKE_DIR/log" | cut -d' ' -f2 | paste -sd' '
}

check() {
  local name="$1"
  shift
  if "$@"
  then
    echo "PASS  $name"
  else
    echo "FAIL  $name"
    failures=$((failures + 1))
  fi
}

run_case stopped
check "A: ROS 2 discovery stays on localhost" \
  grep -qE '^docker run .*-e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST( |$)' "$FAKE_DIR/log"
check "A2: runs the Lyrical image" \
  grep -qE '^docker run .* airost-lyrical$' "$FAKE_DIR/log"
check "A3: Qt high-DPI scaling is off, so RViz's 3D view doesn't flicker" \
  grep -qE '^docker run .*-e QT_ENABLE_HIGHDPI_SCALING=0( |$)' "$FAKE_DIR/log"
check "B: X access only for this user, nothing wider" \
  test "$(grep '^xhost' "$FAKE_DIR/log")" = "xhost +SI:localuser:$(id -un)"

run_case running rebuild
check "C: rebuild replaces the running container (got: $(order))" \
  test "$(order)" = "build rm run"

run_case running
check "D: second terminal attaches and kills nothing (got: $(order))" \
  test "$(order)" = "exec"

if [ "$failures" -gt 0 ]
then
  echo "$failures failed"
  exit 1
fi
echo "all passed"
