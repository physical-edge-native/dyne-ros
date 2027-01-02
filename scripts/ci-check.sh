#!/usr/bin/env bash
# Checks run by CI on Linux, macOS and Windows (and locally, with no hardware).
# File checks and the conversion tests that do not need ROS 2; the ROS 2 build and tests run in
# the ros2 job of .github/workflows/ci.yml.
set -euo pipefail
cd "$(dirname "$0")/.."

fail=0
err() { echo "ci-check: $*" >&2; fail=1; }

# Required files.
for f in DYNE_COMMIT README.md LICENSE-MIT LICENSE-APACHE CLAUDE.md changelog.d/README.md .github/CODEOWNERS; do
  [ -f "$f" ] || err "missing $f"
done

# License: MIT OR Apache-2.0 with the shared copyright line (pena-meta contracts.md).
grep -qx 'Copyright (c) 2026 The Physical-Edge Native contributors' LICENSE-MIT \
  || err "LICENSE-MIT lacks the shared copyright line"
grep -q 'Apache License' LICENSE-APACHE || err "LICENSE-APACHE is not the Apache License"

# README has a status line.
grep -q '^\*\*Status:' README.md || err "README.md has no '**Status:' line"

# Changelog fragments: <issue>.<section>.md
for f in changelog.d/*.md; do
  b=$(basename "$f")
  [ "$b" = README.md ] && continue
  [[ "$b" =~ ^[0-9]+\.(added|changed|deprecated|removed|fixed|security)\.md$ ]] \
    || err "bad changelog fragment name: $f"
done

# No MAC addresses except the documented placeholders (pena-meta data hygiene).
macs=$(git ls-files -z | xargs -0 grep -IEoh '\b([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}\b' 2>/dev/null \
  | tr 'a-f' 'A-F' | grep -vE '^(AA:BB:CC:DD:EE:FF|00:00:00:00:00:00|02:00:00:00:00:0[0-9A-F])$' || true)
[ -z "$macs" ] || err "possible real MAC addresses: $(echo "$macs" | sort -u | tr '\n' ' ')"

# The followed Dyne commit is a full hash.
grep -qxE '[0-9a-f]{40}' DYNE_COMMIT || err "DYNE_COMMIT is not a 40-character commit hash"
# The dyne commit the recorded plans come from.
grep -qxE '[0-9a-f]{40}' dyne_ros/test/data/plans/DYNE_COMMIT || err "dyne_ros/test/data/plans/DYNE_COMMIT is not a 40-character commit hash"

# Conversion tests that need neither ROS 2 nor a broker (ROS 2 tests run in the container job).
PY=
for c in python3 python; do
  # On Windows "python3" can be a stub that only opens the store; check that it runs.
  if command -v "$c" >/dev/null 2>&1 && "$c" -c 'import sys; sys.exit(sys.version_info < (3, 10))' 2>/dev/null; then
    PY=$c; break
  fi
done
if [ -z "$PY" ]; then
  err "no Python found for the conversion tests"
else
  (cd dyne_ros && "$PY" -m unittest discover -s test -p 'test_*.py') || err "conversion tests failed"
fi

[ "$fail" = 0 ] || exit 1
echo "ci-check: PASS"
