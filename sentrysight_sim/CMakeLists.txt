cmake_minimum_required(VERSION 3.16)
project(sentrysight_sim CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)

# On the ROS image Gazebo comes from ros-jazzy-gz-sim-vendor, which has to be found first.
# With a plain gz-harmonic install the second line finds it directly.
find_package(gz_sim_vendor QUIET)
find_package(gz-sim8 REQUIRED)

# The control core is the firmware's own source, not a copy: ../firmware next to this package.
set(TRACKER_CORE "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/lib/tracker_core/src" CACHE PATH "firmware control core")
file(GLOB CORE_SRC CONFIGURE_DEPENDS "${TRACKER_CORE}/*.cpp")
if(NOT CORE_SRC)
  message(FATAL_ERROR "No firmware found in ${TRACKER_CORE}. Keep firmware/ beside sentrysight_sim/, or pass -DTRACKER_CORE=...")
endif()

add_library(SentrySightTracker SHARED src/tracker_system.cpp ${CORE_SRC})
target_include_directories(SentrySightTracker PRIVATE src "${TRACKER_CORE}")
target_link_libraries(SentrySightTracker PRIVATE gz-sim8::gz-sim8)
# Gazebo's package lists its whole GUI stack; keep only the libraries that are really used.
target_link_options(SentrySightTracker PRIVATE -Wl,--as-needed)
target_compile_options(SentrySightTracker PRIVATE -Wall)

install(TARGETS SentrySightTracker DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY models worlds config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/run_sim.py scripts/pilot.py scripts/analyze.py scripts/campaign.py DESTINATION lib/${PROJECT_NAME})
ament_package()
