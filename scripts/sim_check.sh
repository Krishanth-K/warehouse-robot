#!/usr/bin/env bash
# Headless simulation smoke test.
#   scripts/sim_check.sh [seconds=90] [nav=1] [events_file]
# Launches the sim (and Nav2 25 s later), optionally publishes /sim_events from a
# file of "<seconds_after_start> <event>" lines, waits, prints a summary of the
# ontology log, and ALWAYS stops everything it started (scripts/stop_sim.sh).
set -u
DUR=${1:-90}; NAV=${2:-1}; EVENTS=${3:-}
PKG_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WS="$(cd "$PKG_DIR/../.." && pwd)"
LOG_DIR=${SIM_CHECK_LOG_DIR:-${TMPDIR:-/tmp}/startover_sim_check}
mkdir -p "$LOG_DIR"; SIM_LOG="$LOG_DIR/sim.log"; NAV_LOG="$LOG_DIR/nav.log"
trap 'bash "$PKG_DIR/scripts/stop_sim.sh" >/dev/null' EXIT
bash "$PKG_DIR/scripts/stop_sim.sh" >/dev/null
# shellcheck disable=SC1091
set +u; source "$WS/install/setup.bash"; set -u
WORLD="$WS/install/startover/share/startover/worlds/${WORLD:-warehouse.world}"
setsid ros2 launch startover launch_sim.launch.py world:="$WORLD" headless:=true >"$SIM_LOG" 2>&1 &
START=$(date +%s)
if [ "$NAV" = "1" ]; then
  sleep 25
  setsid ros2 launch startover navigation.launch.py >"$NAV_LOG" 2>&1 &
fi
if [ -n "$EVENTS" ] && [ -f "$EVENTS" ]; then
  while read -r t ev; do
    [ -z "${t:-}" ] && continue; case "$t" in \#*) continue;; esac
    now=$(( $(date +%s) - START )); [ "$t" -gt "$now" ] && sleep $(( t - now ))
    ros2 topic pub --once /sim_events std_msgs/msg/String "{data: $ev}" >/dev/null 2>&1
    echo "[sim_check] t=${t}s event=$ev"
  done < "$EVENTS"
fi
now=$(( $(date +%s) - START )); [ "$DUR" -gt "$now" ] && sleep $(( DUR - now ))
echo "=== sim_check summary (${DUR}s, nav=$NAV) logs: $LOG_DIR ==="
echo "tracebacks: $(grep -a -c 'Traceback\|process has died' "$SIM_LOG")"
grep -a -o '\[ontology_node\]: .*' "$SIM_LOG" | sed 's/\x1b\[[0-9;]*m//g' \
  | grep -E 'Fact=|ONTO-NORM|ONTO-DEROGATE|ONTO-VETO|ONTO-DILEMMA|ONTO-EXPLAIN|ONTO-KEEPOUT|ONTO-SPEED|Navigation goal|Situation=' \
  | sed -E 's/\[ontology_node\]: //' | awk '!seen[$0]++' | cut -c1-170 | tail -${SUMMARY_LINES:-40}
grep -a -A12 'Traceback' "$SIM_LOG" | head -30
