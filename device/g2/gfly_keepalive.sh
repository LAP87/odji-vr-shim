#!/system/bin/sh
# G2 (ZV900) lightweight M7/fg_pm keepalive (device-side, root).
#
# The G2 M7/ICC window closes after ~300 s because dji_glasses calls
# fg_rpm_off_sync_suspend() when its fg_pm runtime-PM reference drops.
# Holding one extra runtime-PM reference keeps M7/ICC and the GFLY log alive
# across that timer without restarting dji_glasses (no display/input teardown
# and no leaked references).
#
# Usage:
#   gfly_keepalive.sh start   # hold one fg_pm runtime-PM reference
#   gfly_keepalive.sh stop    # release it (restore power/control=auto)
#   gfly_keepalive.sh status  # show fg_pm, ICC and dji_glasses state
#
# This touches only the runtime-PM policy knob (temporary; restore with
# "stop"). It writes nothing to firmware, /system, /vendor or partitions.

FG="${FG_PM_SYSFS:-/sys/bus/platform/devices/f2600000.fg_pm}"
ICC=/proc/driver/icc

usage() {
  echo "usage: $0 {start|stop|status}" >&2
  exit 2
}

show() {
  echo "control=$(cat "$FG/power/control" 2>&1)"
  echo "runtime_status=$(cat "$FG/power/runtime_status" 2>&1)"
  echo "runtime_usage=$(cat "$FG/power/runtime_usage" 2>&1)"
  echo "glasses_service=$(getprop dji.glasses_service) init.svc=$(getprop init.svc.dji_glasses)"
  grep -E 'status:OPEN|status:CLOSED' "$ICC" 2>/dev/null | head -4
}

case "$1" in
  start)
    if [ ! -e "$FG/power/control" ]; then
      echo "fg_pm sysfs path not found: $FG" >&2
      exit 1
    fi
    if [ "$(cat "$FG/power/control" 2>/dev/null)" = "on" ]; then
      echo "G2 fg_pm keepalive already ON"
      show
      exit 0
    fi
    echo on > "$FG/power/control" || exit 1
    echo "G2 fg_pm keepalive ON"
    show
    ;;
  stop)
    echo auto > "$FG/power/control" || exit 1
    echo "G2 fg_pm keepalive OFF (control=auto)"
    show
    ;;
  status)
    show
    ;;
  *)
    usage
    ;;
esac
