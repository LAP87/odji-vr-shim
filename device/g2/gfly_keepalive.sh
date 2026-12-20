#!/system/bin/sh
# Optional G2 keepalive: restart dji_glasses periodically so M7/ICC and the
# GFLY log stay active beyond the ~300 s auto-disable. Run as root on the G2.
# Usage: gfly_keepalive.sh [interval_seconds]
# Note: restarting dji_glasses may transiently affect UI/display state.
INTERVAL="${1:-40}"
while true; do
  sleep "$INTERVAL"
  setprop dji.glasses_service 0
  sleep 1
  setprop dji.glasses_service 1
  sleep 2
done
