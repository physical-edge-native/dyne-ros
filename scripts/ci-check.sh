#!/usr/bin/env bash
# Checks run by CI on Linux, macOS and Windows (and locally, with no hardware).
# For now these are file checks only; ROS 2 build and tests will be added with the package.
set -euo pipefail
cd "$(dirname "$0")/.."

fail=0
err() { echo "ci-check: $*" >&2; fail=1; }

# Required files.
for f in README.md LICENSE-MIT LICENSE-APACHE CLAUDE.md changelog.d/README.md .github/CODEOWNERS; do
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

[ "$fail" = 0 ] || exit 1
echo "ci-check: PASS"
