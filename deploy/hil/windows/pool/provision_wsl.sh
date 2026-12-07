#!/usr/bin/env bash
# The Linux user of a distribution that pool_up.py has just installed (`wsl --install --no-launch`), so that nobody has
# to answer Ubuntu's first-run questions. Run as root, once, only on a distribution pool_up.py created itself:
#   wsl -d Ubuntu-24.04 -u root --cd <repo> -- bash deploy/hil/windows/pool/provision_wsl.sh
# User "uw", uid 1000, no password (it cannot log in from outside), sudo without one; systemd on; "uw" is the default.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "[provision] run as root" >&2; exit 1; }

if ! getent passwd 1000 >/dev/null; then
    useradd --create-home --uid 1000 --shell /bin/bash --groups sudo uw
fi
user=$(getent passwd 1000 | cut -d: -f1)
printf '%s ALL=(ALL) NOPASSWD:ALL\n' "$user" > /etc/sudoers.d/90-uw
chmod 440 /etc/sudoers.d/90-uw

touch /etc/wsl.conf
grep -q '^systemd=true' /etc/wsl.conf || printf '[boot]\nsystemd=true\n' >> /etc/wsl.conf
grep -q '^\[user\]' /etc/wsl.conf || printf '[user]\ndefault=%s\n' "$user" >> /etc/wsl.conf
echo "[provision] default user $user, systemd on (from the next start of the distribution)"
