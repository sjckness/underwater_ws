#!/usr/bin/env bash
# The SSH key of the WSL distribution for the bench Pi (hil.bat setup). Host, user and options come from the target, so
# deploy/targets/hil-pi.local is respected.
#   hil_ssh.sh check [target]   exit 0 if a command runs on the Pi without a password
#   hil_ssh.sh setup [target]   makes a key if there is none and copies it to the Pi (its password, once)
set -euo pipefail
cd "$(dirname "$0")/../../.."
mapfile -t T < <(python3 - "${2:-hil-pi}" <<'PY'
import sys
sys.path.insert(0, ".")
from uw import targets
t = targets.load(sys.argv[1])
print(f"{t['user']}@{t['host']}")
print(t.get("ssh_port") or 22)
print("\n".join(str(o) for o in t.get("ssh_options", [])))
PY
)
host=${T[0]} port=${T[1]} opts=("${T[@]:2}")
case "${1:-}" in
    check)
        ssh -o BatchMode=yes -o ConnectTimeout=5 -p "$port" "${opts[@]}" "$host" true
        ;;
    setup)
        [ -f ~/.ssh/id_ed25519 ] || ssh-keygen -q -t ed25519 -N "" -f ~/.ssh/id_ed25519
        ssh-copy-id -i ~/.ssh/id_ed25519.pub -p "$port" "${opts[@]}" "$host"
        ;;
    *)
        sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
        exit 2
        ;;
esac
