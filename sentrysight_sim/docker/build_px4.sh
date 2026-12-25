#!/usr/bin/env bash
# Fetches PX4 and builds its Gazebo simulator:  build_px4.sh TARGET_DIR
# Only the parts that a simulated quadcopter needs, so no OpenCV, GStreamer or ARM compiler.
set -eo pipefail
DIR=${1:?target folder}
VERSION=${PX4_VERSION:-v1.18.0}          # the version this simulation was tested with

[ -d "$DIR/.git" ] || git clone --depth 1 --branch "$VERSION" https://github.com/PX4/PX4-Autopilot.git "$DIR"
cd "$DIR"
git submodule update --init --recursive --depth 1 \
  Tools/simulation/gz src/modules/mavlink/mavlink src/drivers/gps/devices src/lib/events/libevents \
  src/lib/crypto/monocypher src/lib/crypto/libtomcrypt src/lib/crypto/libtommath \
  src/lib/heatshrink/heatshrink src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client
echo 'CONFIG_MODULES_SIMULATION_GZ_PLUGINS=n' > boards/px4/sitl/sentrysight.px4board

# ROS's own Gazebo packages live in one folder each; CMake has to be told about them.
for d in /opt/ros/jazzy/opt/*_vendor; do
  [ -d "$d" ] || continue
  export CMAKE_PREFIX_PATH="$d:$CMAKE_PREFIX_PATH" LD_LIBRARY_PATH="$d/lib:$LD_LIBRARY_PATH" PKG_CONFIG_PATH="$d/lib/pkgconfig:$PKG_CONFIG_PATH"
done
make px4_sitl_sentrysight

# PX4 builds without complaint when it does not find Gazebo, but then it cannot fly here.
[ -x build/px4_sitl_sentrysight/bin/px4-gz_bridge ] || { echo "PX4 was built without its Gazebo bridge: gz-transport13 was not found" >&2; exit 1; }
echo "PX4 $VERSION is ready in $DIR"
