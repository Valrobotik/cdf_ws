#!/bin/bash
# Retry the standard controller_manager spawner if its service discovery
# races the controller manager.  No fixed sleep is used before success.
set -u
args=()
while [ "$#" -gt 0 ]; do
  if [ "$1" = "--ros-args" ]; then
    break
  fi
  args+=("$1")
  shift
done
for attempt in $(seq 1 12); do
  if ros2 run controller_manager spawner "${args[@]}"; then
    exit 0
  fi
  echo "controller spawner retry $attempt failed" >&2
  sleep 1
done
exit 1
