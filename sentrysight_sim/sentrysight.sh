#!/usr/bin/env bash
# Runs the SentrySight simulation in Podman. From fish:  bash sentrysight.sh COMMAND
#
#   check                      is everything there?
#   build                      make the image (PX4: 10 to 30 min, once) and compile the simulation
#   fly SCENARIO [options]     one automatic flight                e.g. fly orbit --seed 2
#   watch SCENARIO [options]   the same with the Gazebo window
#   keyboard [SCENARIO]        fly it yourself with the keyboard, with the Gazebo window
#   qgc [SCENARIO]             fly it yourself with QGroundControl running on this computer
#   ros SCENARIO               one flight with the ROS 2 topics on this computer's network
#   campaign [options]         all flights and the result table    e.g. campaign --seeds 1 2 3 --jobs 2
#   shell                      a shell in the container
#
# Results go to ../results. Nothing outside this project folder is changed, except the new image
# localhost/sentrysight-sim and the volume sentrysight_build.
set -euo pipefail
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
PROJECT=$(dirname "$HERE")
BASE=${BASE:-localhost/spray-sim:gz}
IMAGE=localhost/sentrysight-sim:latest
LIB=/build/install/sentrysight_sim/lib/sentrysight_sim

in_container() {      # in_container "podman options" command...
  local extra=$1; shift
  local tty=(); if [ -t 0 ] && [ -t 1 ]; then tty=(-it); fi
  mkdir -p "$PROJECT/results"
  # shellcheck disable=SC2086
  podman run --rm --init "${tty[@]}" --security-opt label=disable \
    -v "$PROJECT:/project" -v sentrysight_build:/build -w /project/results \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" $extra "$IMAGE" \
    bash -c 'source /opt/ros/jazzy/setup.bash; [ -f /build/install/setup.bash ] && source /build/install/setup.bash; exec "$@"' _ "$@"
}

window() {            # options that let the container open a window and use the graphics card
  [ -n "${DISPLAY:-}" ] || { echo "no DISPLAY: start this from a desktop session, or use 'fly' instead" >&2; exit 1; }
  local o="-e DISPLAY=$DISPLAY -e QT_QPA_PLATFORM=xcb -v /tmp/.X11-unix:/tmp/.X11-unix"
  if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then o+=" -e XAUTHORITY=/tmp/.xauth -v $XAUTHORITY:/tmp/.xauth:ro"; fi
  if [ -e /dev/dri ]; then o+=" --device /dev/dri"; fi
  if [ -e /etc/cdi/nvidia.yaml ] || [ -e /var/run/cdi/nvidia.yaml ]; then o+=" --device nvidia.com/gpu=all"; fi
  echo "$o"
}

cmd=${1:-help}; shift || true
case $cmd in
  check)
    ok=1
    command -v podman >/dev/null || { echo "podman: missing"; exit 1; }
    podman image exists "$BASE" && echo "base image $BASE: found" || { echo "base image $BASE: MISSING"; ok=0; }
    podman image exists "$IMAGE" && echo "simulation image: built" || echo "simulation image: not built yet"
    for f in firmware/lib/tracker_core/src/tc_tracker.cpp sentrysight_sim/models/cpe710_tracker/meshes/tilt.obj sentrysight_sim/CMakeLists.txt; do
      if [ -f "$PROJECT/$f" ]; then echo "$f: found"; else echo "$f: MISSING"; ok=0; fi
    done
    echo "free space for images: $(df -h --output=avail "$(podman info --format '{{.Store.GraphRoot}}')" | tail -1) (6 GB needed)"
    [ $ok = 1 ] ;;
  build)
    podman build -t "$IMAGE" --build-arg BASE="$BASE" -f "$HERE/docker/Containerfile" "$HERE/docker"
    in_container "" colcon --log-base /build/log build --base-paths /project/sentrysight_sim --build-base /build/build --install-base /build/install ;;
  fly)      in_container "" python3 $LIB/run_sim.py --out /project/results --scenario "$@" ;;
  watch)    o=$(window); in_container "$o" python3 $LIB/run_sim.py --out /project/results --gui true --scenario "$@" ;;
  keyboard) o=$(window); in_container "$o" python3 $LIB/run_sim.py --out /project/results --gui true --fly keyboard --scenario "${1:-orbit}" ;;
  qgc)      o=$(window); in_container "$o --network host" python3 $LIB/run_sim.py --out /project/results --gui true --fly qgc --scenario "${1:-orbit}" ;;
  ros)      in_container "--network host --ipc host" ros2 launch sentrysight_sim sim.launch.py gui:=false out:=/project/results scenario:="${1:-orbit}" ;;
  campaign) in_container "" python3 $LIB/campaign.py --out /project/results "$@" ;;
  shell)    in_container "" bash ;;
  *)        sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//' ;;
esac
