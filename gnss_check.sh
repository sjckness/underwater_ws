#!/usr/bin/env bash
# Precision and accuracy of the RTK GNSS: docs/GNSS_CHECK.md. All the logic is in `uw gnss check`; this only
# picks the interpreter and keeps the computer awake while a test runs.
#   ./gnss_check.sh doctor | static --point P1 [--quick] | analyze SESSION | compare S1 S2 ... | static --sim
set -euo pipefail
here=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
export PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}"
cmd=("${UW_PYTHON:-python3}" -m uw gnss check "$@")
case "${1:-}" in
  doctor|static|dynamic)
    if command -v systemd-inhibit >/dev/null && systemd-inhibit --what=sleep true 2>/dev/null; then
      exec systemd-inhibit --what=sleep:idle:handle-lid-switch --who="gnss check" --why="misura GNSS in corso" \
        env UW_GNSS_INHIBIT=1 "${cmd[@]}"
    fi ;;
esac
exec "${cmd[@]}"
