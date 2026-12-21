#!/usr/bin/env bash
# Tutto il banco con un comando: la simulazione (fisica qui, relay sulla Pi), la dashboard GNSS con il
# ricevitore attaccato alla Pi, e le due pagine nel browser (Cockpit e GNSS).
#
#   deploy/hil/avvia.sh            avvia (ogni modifica sulla Pi viene chiesta; -y per non chiedere)
#   deploy/hil/avvia.sh stop       ferma dashboard e simulazione
#   deploy/hil/avvia.sh status
#
# Ambiente: VEHICLE=boat|rov (default boat), TARGET (default hil-pi). L'NTRIP si attiva da solo se
# deploy/hil/gnss/gnss.local ha host e mount. Il firmware sulla Pi NON viene cambiato qui:
# `python -m uw hil pi setup --vehicle boat|rov`.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/../.."

TARGET=${TARGET:-hil-pi}
VEHICLE=${VEHICLE:-boat}
RUN=${XDG_CACHE_HOME:-$HOME/.cache}/uw/gnss
PIDFILE=$RUN/live.pid
LOG=$RUN/live.log

CMD=start
YES=()
for a in "$@"; do
  case $a in
    start|stop|status) CMD=$a ;;
    -y|--yes) YES=(--yes) ;;
    *) echo "uso: $0 [start|stop|status] [-y]" >&2; exit 2 ;;
  esac
done

URL=$(python3 -c 'import sys; from uw import targets
t = targets.load(sys.argv[1], quiet=True); print(t.get("blueos_url") or "http://" + t["host"])' "$TARGET")
read -r PORT NTRIP < <(python3 -c 'from uw.gnss import load_config
c = load_config(); n = c["ntrip"]
print(c["http"]["port"], "--ntrip" if n.get("host") and n.get("mount") else "")')
DASH=http://127.0.0.1:$PORT

hil() { python3 -m uw hil pi "$1" --target "$TARGET" --vehicle "$VEHICLE" "${YES[@]}"; }
dash_up() { curl -sf -m3 "$DASH/api/state" >/dev/null 2>&1; }
our_dash() {   # la dashboard avviata da questo script, se è ancora lei
  [[ -f $PIDFILE ]] && grep -qa gnss "/proc/$(<"$PIDFILE")/cmdline" 2>/dev/null
}

case $CMD in
status)
  hil status
  if dash_up; then echo "dashboard GNSS: $DASH"; else echo "dashboard GNSS: ferma"; fi
  ;;

stop)
  if our_dash; then
    kill "$(<"$PIDFILE")" && echo "dashboard GNSS fermata"
  elif dash_up; then
    echo "c'è una dashboard su $DASH non avviata da questo script: la lascio accesa"
  fi
  rm -f "$PIDFILE"
  hil down
  ;;

start)
  if ! curl -sf -m8 -o /dev/null "$URL/"; then
    echo "la Pi non risponde su $URL: cavo e alimentazione? L'IP viene dal DHCP: se è cambiato," >&2
    echo "aggiornalo in deploy/targets/$TARGET.local" >&2
    exit 1
  fi

  hil up
  STATE=$(hil status)          # captured: `| grep -q` would cut the pipe and, with pipefail, lose the match
  if [[ $VEHICLE == boat && $STATE == *SUBMARINE* ]]; then
    echo "ATTENZIONE: sulla Pi c'è ArduSub. Per la barca: python -m uw hil pi setup --target $TARGET --vehicle boat" >&2
  fi

  if dash_up; then
    echo "dashboard GNSS: già attiva su $DASH"
  else
    mkdir -p "$RUN"
    setsid nohup python3 -m uw gnss live --target "$TARGET" $NTRIP >"$LOG" 2>&1 </dev/null &
    echo $! >"$PIDFILE"
    for _ in $(seq 30); do
      dash_up && break
      our_dash || break
      sleep 1
    done
    if dash_up; then
      echo "dashboard GNSS: $DASH ${NTRIP:+(con NTRIP)}(log: $LOG)"
    else
      echo "la dashboard GNSS non è partita (la simulazione sì):" >&2
      tail -n 5 "$LOG" >&2
    fi
  fi

  # la porta di Cockpit la assegna Docker: la si chiede a Docker sulla Pi (l'elenco servizi di BlueOS può
  # non essere pronto subito dopo un riavvio)
  COCKPIT=$(python3 -c 'import re, sys
from uw import targets
from uw.remote import Remote
t = targets.load(sys.argv[1], quiet=True)
out = Remote(t).sh(t.get("docker", "docker") + " ps --format \"{{.Names}} {{.Ports}}\"", timeout=30)
for line in out.splitlines():
    m = re.search(r":(\d+)->", line)
    if "cockpit" in line.split()[0].lower() and m:
        print(sys.argv[2] + ":" + m.group(1))
        break' "$TARGET" "$URL" 2>/dev/null || true)
  COCKPIT=${COCKPIT:-$URL}

  echo
  echo "Cockpit  $COCKPIT"
  echo "GNSS     $DASH"
  echo "BlueOS   $URL"
  if [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] && command -v xdg-open >/dev/null; then
    xdg-open "$COCKPIT" >/dev/null 2>&1 &
    dash_up && { sleep 1; xdg-open "$DASH" >/dev/null 2>&1 & }
  fi
  ;;
esac
