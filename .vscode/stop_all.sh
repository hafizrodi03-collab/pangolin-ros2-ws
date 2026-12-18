#!/usr/bin/env bash
# stop_all.sh  -  stops the simulation and everything it started.  Safe to run when nothing is running.
#   bash .vscode/stop_all.sh                  stop everything, including the keyboard driving
#   bash .vscode/stop_all.sh --before-start   quiet clean-up of leftovers before a new start (keeps the keyboard driving)
#
# 1. politely: every running "ros2 launch" gets Ctrl+C, so it shuts its own programs down
# 2. then whatever is still alive is closed (Gazebo sometimes stays behind), first gently, then by force

# The programs that make up the simulation (matched against their command lines)
SIM='ign gazebo|gz sim|ros_gz_bridge|ros_gz_sim|parameter_bridge|robot_state_publisher|joint_state_publisher|static_transform_publisher|async_slam_toolbox_node|rviz2|lib/nav2_|component_container'
KEYBOARD='teleop_twist_keyboard'
LAUNCH='ros2 launch'

QUIET=0
[ "$1" = "--before-start" ] && QUIET=1
say() { [ "$QUIET" = 1 ] || echo "$@"; }

# This script and the shells above it (the one VS Code started for this task) are never touched.
SAFE=" $$ "
p=$$
while [ "${p:-0}" -gt 1 ]; do
  p=$(ps -o ppid= -p "$p" 2>/dev/null | tr -d ' ')
  SAFE="$SAFE$p "
done

alive() {   # alive <pid>: still running (a finished program waiting to be collected does not count)
  local s
  s=$(ps -o stat= -p "$1" 2>/dev/null)
  [ -n "$s" ] && [ "${s#Z}" = "$s" ]
}

find_pids() {   # find_pids <regex>: ids of matching programs, one per line
  local pid
  for pid in $(pgrep -f -- "$1" 2>/dev/null); do
    case "$SAFE" in *" $pid "*) continue ;; esac
    [ "$pid" = "$BASHPID" ] && continue
    alive "$pid" && echo "$pid"
  done
}

wait_gone() {   # wait_gone <seconds> <pid>...: wait until all of them have ended
  local n=$(( $1 * 5 )) pid any
  shift
  while [ "$n" -gt 0 ]; do
    any=0
    for pid in "$@"; do alive "$pid" && any=1; done
    [ "$any" = 0 ] && return 0
    sleep 0.2
    n=$(( n - 1 ))
  done
  return 1
}

DID=0

if [ "$QUIET" = 0 ]; then
  pids=$(find_pids "$LAUNCH")
  if [ -n "$pids" ]; then
    DID=1
    say "Asking the running launch to shut down (same as pressing Ctrl+C, can take about 10 seconds) ..."
    kill -INT $pids 2>/dev/null
    wait_gone 12 $pids
  fi
fi

PATTERN="$SIM"
[ "$QUIET" = 0 ] && PATTERN="$SIM|$KEYBOARD|$LAUNCH"

for sig in TERM KILL; do
  pids=$(find_pids "$PATTERN")
  [ -z "$pids" ] && break
  DID=1
  if [ "$sig" = TERM ]; then say "Closing programs that are still running:"; else say "Forcing the rest to close:"; fi
  for pid in $pids; do
    line=$(ps -o pid=,args= -p "$pid" 2>/dev/null | cut -c1-110)
    [ -n "$line" ] && say "  $line"
  done
  kill -"$sig" $pids 2>/dev/null
  wait_gone 4 $pids
done

left=$(find_pids "$PATTERN")
if [ -n "$left" ]; then
  echo "WARNING: could not close process(es): $(echo $left)"
elif [ "$QUIET" = 1 ]; then
  [ "$DID" = 1 ] && echo "Cleaned up leftovers from an earlier run."
elif [ "$DID" = 1 ]; then
  echo "Everything is stopped."
else
  echo "Nothing was running."
fi
exit 0
