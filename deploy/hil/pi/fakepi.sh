#!/usr/bin/env bash
# The fake Pi on linus (deploy/docker/hil_pi/compose.yaml, docs/HIL_PI.md): up | down | status | shell
#
#   up      the docker-in-docker "Pi", then BlueOS 1.4.7's core inside it, with the binds and settings BlueOS's
#           bootstrap gives it on a vehicle (bootstrap/startup.json.default at tag 1.4.7) and the /root/.config/blueos
#           -> /root/.config mount the bootstrap adds. Services that would reconfigure the "Pi"'s network
#           (cable_guy, wifi) or need a real host (commander) are off, as in the pool's BlueOS.
#   down    stops both (the volumes keep BlueOS's settings and the images; `down --volumes` forgets them)
#   status  containers, BlueOS's web server, the autopilot board
#   shell   a shell on the "Pi" (sh: it is Alpine)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COMPOSE=(docker compose -f "$HERE/../../docker/hil_pi/compose.yaml")
PI=uw-hilpi-fakepi
CORE_IMAGE="${BLUEOS_CORE_IMAGE:-bluerobotics/blueos-core:1.4.7}"
ADDR=172.31.251.2

pi() { docker exec -i "$PI" "$@"; }

up() {
    "${COMPOSE[@]}" up -d fakepi
    echo "fakepi: waiting for its Docker daemon"
    for _ in $(seq 60); do pi docker info >/dev/null 2>&1 && break; sleep 1; done
    pi docker info >/dev/null
    # A recreated "Pi" has a new /etc but keeps blueos-core (a volume), which its daemon restarts before this script: a
    # bind whose source is missing becomes an empty directory, and BlueOS then never starts
    pi sh -c 'for f in /etc/machine-id /etc/dhcpcd.conf /etc/resolv.conf.host; do
        if [ -d "$f" ]; then docker rm -f blueos-core >/dev/null 2>&1; rmdir "$f"; fi; done'
    pi sh -c 'mkdir -p /root/.config/blueos /usr/blueos/userdata /usr/blueos/extensions /usr/blueos/bin /etc/blueos \
        /var/logs/blueos /run/udev /var/run/dbus /var/run/wpa_supplicant /tmp/wpa_playground /home/pi/.ssh \
        /home/pi/.docker /root/.docker
      [ -s /etc/machine-id ] || tr -d - < /proc/sys/kernel/random/uuid > /etc/machine-id
      touch /etc/dhcpcd.conf /etc/resolv.conf.host'
    if [ -z "$(pi docker images -q "$CORE_IMAGE")" ]; then
        echo "fakepi: pulling $CORE_IMAGE into the fake Pi"
        pi docker pull "$CORE_IMAGE"
    fi
    if [ "$(pi docker inspect -f '{{.State.Running}}' blueos-core 2>/dev/null || true)" != true ]; then
        pi docker rm -f blueos-core >/dev/null 2>&1 || true
        echo "fakepi: starting blueos-core ($CORE_IMAGE)"
        pi docker run -d --name blueos-core --network host --privileged --restart unless-stopped \
            -e BLUEOS_DISABLE_STARTUP_UPDATE=true -e BLUEOS_DISABLE_MEMORY_LIMIT=true \
            -e BLUEOS_DISABLE_SERVICES=cable_guy,wifi,commander \
            -v /dev/:/dev/:rw -v /sys/:/sys/:rw \
            -v /var/run/wpa_supplicant:/var/run/wpa_supplicant:rw -v /tmp/wpa_playground:/tmp/wpa_playground:rw \
            -v /var/run/docker.sock:/var/run/docker.sock:rw -v /var/logs/blueos:/var/logs/blueos:rw \
            -v /run/udev:/run/udev:ro -v /home/pi/.ssh:/home/pi/.ssh:rw -v /home/pi/.docker:/home/pi/.docker:rw \
            -v /root/.docker:/root/.docker:rw -v /etc/blueos:/etc/blueos:rw -v /etc/machine-id:/etc/machine-id:ro \
            -v /etc/dhcpcd.conf:/etc/dhcpcd.conf:rw -v /usr/blueos/userdata:/usr/blueos/userdata:rw \
            -v /usr/blueos/extensions:/usr/blueos/extensions:rw -v /usr/blueos/bin:/usr/blueos/bin:rw \
            -v /etc/resolv.conf.host:/etc/resolv.conf.host:ro -v /var/run/dbus:/var/run/dbus:rw \
            -v /root/.config/blueos:/root/.config:rw \
            "$CORE_IMAGE" >/dev/null
    fi
    echo "fakepi: waiting for BlueOS on http://$ADDR"
    for _ in $(seq 120); do curl -sf -o /dev/null "http://$ADDR/" && break; sleep 2; done
    status
}

status() {
    "${COMPOSE[@]}" ps --format '{{.Name}}\t{{.Status}}' || true
    pi docker ps --format '  {{.Names}}\t{{.Image}}\t{{.Status}}' 2>/dev/null || true
    printf 'BlueOS web: '; curl -s -o /dev/null -w '%{http_code}\n' "http://$ADDR/" || echo down
    printf 'autopilot board: '; curl -s "http://$ADDR/ardupilot-manager/v1.0/board" || echo '?'; echo
}

case "${1:-status}" in
    up) up ;;
    down) shift; "${COMPOSE[@]}" down "$@" ;;
    status) status ;;
    shell) docker exec -it "$PI" sh ;;
    *) echo "usage: $0 up|down [--volumes]|status|shell" >&2; exit 2 ;;
esac
