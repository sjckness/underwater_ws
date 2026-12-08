#!/usr/bin/env bash
# M11 pool on the Work machine: the WSL2 half of scenario B (deploy/hil/windows/pool/README.md). Isaac and the physics process
# run on Windows (run_pool.bat); here, in WSL's host networking with mirrored networking (127.0.0.1 is Windows'),
# run ArduSub SITL, mediamtx, BlueOS and the Water Linked DVL extension (deploy/docker/pool/compose.yaml, profile "work").
# On Windows 10 there is no mirrored networking: WSL is behind a NAT and Windows is its default gateway, at an address
# that may change at every restart. $WIN below is Windows as seen from here in either mode, looked up at every call.
#
# Inside the WSL distribution, from anywhere in the repo, or from Windows through run_pool.bat:
#   bash deploy/hil/windows/pool/stack.sh up            the stack up (the SITL image is built the first time, ~3 min)
#   bash deploy/hil/windows/pool/stack.sh restart-sitl  a fresh ArduSub for a fresh physics process (docs/pool.md: before every
#                                            uw pool, or its EKF keeps the old vehicle's heading)
#   bash deploy/hil/windows/pool/stack.sh fast-sitl     for pool_up.py --bench: ArduSub no longer held to real time, until `up`
#   bash deploy/hil/windows/pool/stack.sh configure     BlueOS's Manual board, the video stream and the DVL extension; waits for
#                                            the vehicle (uw pool up), up to WAIT seconds (default 600).
#                                            Log: output/pool/blueos_setup.log
#   bash deploy/hil/windows/pool/stack.sh status        what answers, link by link
#   bash deploy/hil/windows/pool/stack.sh smoke [--dvl] sim/tools/pool_smoke.py: flies the vehicle through SITL and checks it
#   bash deploy/hil/windows/pool/stack.sh logs [svc]    the last lines of the containers' logs
#   bash deploy/hil/windows/pool/stack.sh down          everything off (BlueOS's settings, SITL's eeprom stay in volumes)
#   bash deploy/hil/windows/pool/stack.sh ready         for pool_up.py: NO_SYSTEMD | NO_DOCKER | DOCKER_OK, then MODE=<networking>,
#                                            HOST=<Windows seen from here>, GUEST=<this side's address/prefix>
#   bash deploy/hil/windows/pool/stack.sh is-up         for pool_up.py: exit 0 if BlueOS's container runs
#   bash deploy/hil/windows/pool/stack.sh fetch         the images, without starting anything (install.bat)
set -euo pipefail
cd "$(dirname "$0")/../../../.."
COMPOSE=(docker compose -f deploy/docker/pool/compose.yaml --profile work)
BLUEOS=http://127.0.0.1
DVL_PAGE=http://127.0.0.1:9001
RTSP=rtsp://127.0.0.1:8654/rov

MODE=$(wslinfo --networking-mode 2>/dev/null || true)
MODE=${MODE:-nat}           # no wslinfo: a WSL from before mirrored networking
if [ "$MODE" = mirrored ]; then WIN=127.0.0.1; else WIN=$(ip -4 route show default | awk '{print $3; exit}'); fi
default_host() {            # VAR VALUE: for compose, unless the shell or deploy/docker/pool/.env says otherwise
    if [ -z "${!1:-}" ] && ! grep -qs "^$1=" deploy/docker/pool/.env; then export "$1=$2"; fi
}
default_host PHYSICS_HOST "$WIN"
default_host DVL_HOST "$WIN:8061"

probe() {   # probe NAME URL: one line, ok or the reason
    local out
    if out=$(curl -fsS -m 3 "$2" 2>&1); then
        printf '  [ok]   %-34s %s\n' "$1" "$(printf '%s' "$out" | tr -d '\n' | cut -c1-90)"
    else
        printf '  [FAIL] %-34s %s\n' "$1" "$(printf '%s' "$out" | tail -1 | cut -c1-90)"
    fi
}

case "${1:-}" in
    up)
        docker image inspect uw-ardusub:4.5.7 >/dev/null 2>&1 || "${COMPOSE[@]}" build sitl
        "${COMPOSE[@]}" up -d
        ;;
    restart-sitl)
        "${COMPOSE[@]}" restart sitl
        ;;
    fast-sitl)
        SITL_SPEEDUP=50 "${COMPOSE[@]}" up -d sitl
        ;;
    configure)
        shift
        mkdir -p output/pool
        python3 sim/tools/pool_blueos_setup.py --blueos "$BLUEOS" --rtsp "$RTSP" --dvl "$DVL_PAGE" \
            --wait "${WAIT:-600}" "$@" 2>&1 | tee output/pool/blueos_setup.log
        ;;
    status)
        echo "networking: $MODE, Windows is $WIN"
        docker ps -a --filter name=uw-pool --format '  {{.Names}}: {{.Status}}'
        probe "BlueOS (WSL, port 80)" "$BLUEOS/ardupilot-manager/v1.0/board"
        probe "ArduSub heartbeat in BlueOS" "$BLUEOS/mavlink2rest/mavlink/vehicles/1/components/1/messages/HEARTBEAT"
        probe "A50 emulated (Windows, 8061)" "http://$WIN:8061/api/v1/about"
        probe "DVL extension (WSL, 9001)" "$DVL_PAGE/get_status"
        probe "DVL gateway (bridge .3)" "http://172.31.250.3/cable-guy/v1.0/ethernet"
        probe "camera publishing (mediamtx)" "http://127.0.0.1:9997/v3/paths/get/rov"
        probe "BlueOS video streams" "$BLUEOS/mavlink-camera-manager/streams"
        ;;
    smoke)
        shift
        python3 sim/tools/pool_smoke.py --simctl "$WIN:9020" "$@"
        ;;
    logs)
        shift
        "${COMPOSE[@]}" logs --tail 40 "$@"
        ;;
    down)
        "${COMPOSE[@]}" down
        ;;
    ready)      # one word per line: a script as an argument would go through wsl.exe's and a shell's quoting
        if [ "$(ps -p 1 -o comm=)" != systemd ]; then
            echo NO_SYSTEMD
        elif docker info >/dev/null 2>&1; then
            echo DOCKER_OK
        else
            echo NO_DOCKER
        fi
        echo "MODE=$MODE"
        echo "HOST=$WIN"
        echo "GUEST=$(ip -4 -o addr show dev "$(ip -4 route show default | awk '{print $5; exit}')" | awk '{print $4; exit}')"
        ;;
    is-up)
        [ -n "$(docker ps -q --filter name=uw-pool-blueos)" ]
        ;;
    fetch)
        docker image inspect uw-ardusub:4.5.7 >/dev/null 2>&1 || "${COMPOSE[@]}" build sitl
        "${COMPOSE[@]}" pull --ignore-buildable --quiet
        ;;
    *)
        sed -n '2,23p' "$0" | sed 's/^# \{0,1\}//'
        exit 2
        ;;
esac
