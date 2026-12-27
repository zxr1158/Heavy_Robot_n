cmake_minimum_required(VERSION 3.16)
project(heavy_robot LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)

set(TELEMETRY_PAGE "${CMAKE_CURRENT_SOURCE_DIR}/web/telemetry.html")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${TELEMETRY_PAGE}")
file(READ "${TELEMETRY_PAGE}" TELEMETRY_PAGE_HTML)
configure_file(src/telemetry_page.cpp.in generated/telemetry_page.cpp @ONLY)

add_subdirectory(ipc)

# IgH EtherCAT master (userspace library). Default install prefix is /usr/local.
find_path(ECRT_INCLUDE_DIR ecrt.h HINTS /usr/local/include /usr/include)
find_library(ETHERCAT_LIBRARY NAMES ethercat HINTS /usr/local/lib /usr/lib)
if(NOT ECRT_INCLUDE_DIR OR NOT ETHERCAT_LIBRARY)
  message(FATAL_ERROR
    "IgH EtherCAT master not found (ecrt.h / libethercat).\n"
    "Install IgH under /usr/local, or pass -DECRT_INCLUDE_DIR=... -DETHERCAT_LIBRARY=...")
endif()

add_library(heavy_robot_core STATIC
  src/config.cpp
  src/profile.cpp
  src/command.cpp
  # algorithm/: reusable math, no state beyond what it is handed
  src/algorithm/mecanum.cpp
  src/algorithm/pid.cpp
  # module/: one mechanism each, driven by commands from the task layer
  src/module/chassis.cpp
  src/module/gimbal.cpp
  src/module/pitch.cpp
  src/module/friction.cpp
  src/module/trigger.cpp
  src/module/gantry.cpp
  src/module/head_slide.cpp
  src/module/head_latch.cpp
  src/module/head_jog.cpp
  src/module/heading_follow.cpp
  # task/: decides what the robot should do from the reported state
  src/task/remote_task.cpp
  # control/: one controller per board, wired through BoardControl
  src/control/robot_control.cpp
  src/control/launcher_control.cpp
  # gateway/: raw CAN frames <-> motors (the only code that knows CAN)
  src/gateway/frame.cpp
  src/gateway/gateway_link.cpp
  src/gateway/head_handshake.cpp
  src/gateway/motor_bus.cpp
  src/gateway/slave_channel.cpp
  # sensors/: raw DR16 / IMU samples -> RemoteState / ImuState
  src/sensors/dr16.cpp
  src/sensors/remote.cpp
  src/sensors/imu.cpp
  # estimation/: attitude from the raw IMU sample
  src/estimation/attitude.cpp
  src/ethercat_master.cpp
  src/can_capture.cpp
  src/cyclic_worker.cpp
  src/print_worker.cpp
  src/telemetry.cpp
  ${CMAKE_CURRENT_BINARY_DIR}/generated/telemetry_page.cpp
  src/application.cpp
)

target_include_directories(heavy_robot_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${ECRT_INCLUDE_DIR}
)
target_compile_definitions(heavy_robot_core PUBLIC _GNU_SOURCE)
target_compile_options(heavy_robot_core PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(heavy_robot_core PUBLIC
  posix_mailbox
  ${ETHERCAT_LIBRARY}
  Threads::Threads
  m
)

add_executable(heavy_robot app/main.cpp)
target_link_libraries(heavy_robot PRIVATE heavy_robot_core)
target_compile_options(heavy_robot PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING)
  add_executable(head_handshake_test tests/head_handshake_test.cpp)
  target_link_libraries(head_handshake_test PRIVATE heavy_robot_core)
  add_test(NAME head_handshake_test COMMAND head_handshake_test)

  add_executable(head_latch_test tests/head_latch_test.cpp)
  target_link_libraries(head_latch_test PRIVATE heavy_robot_core)
  add_test(NAME head_latch_test COMMAND head_latch_test)

  add_executable(head_slide_test tests/head_slide_test.cpp)
  target_link_libraries(head_slide_test PRIVATE heavy_robot_core)
  add_test(NAME head_slide_test COMMAND head_slide_test)

  add_executable(remote_wheel_test tests/remote_wheel_test.cpp)
  target_link_libraries(remote_wheel_test PRIVATE heavy_robot_core)
  add_test(NAME remote_wheel_test COMMAND remote_wheel_test)

  add_executable(motor_bus_test tests/motor_bus_test.cpp)
  target_link_libraries(motor_bus_test PRIVATE heavy_robot_core)
  add_test(NAME motor_bus_test COMMAND motor_bus_test)

  add_executable(imu_test tests/imu_test.cpp)
  target_link_libraries(imu_test PRIVATE heavy_robot_core)
  add_test(NAME imu_test COMMAND imu_test)

  add_executable(friction_test tests/friction_test.cpp)
  target_link_libraries(friction_test PRIVATE heavy_robot_core)
  add_test(NAME friction_test COMMAND friction_test)

  add_executable(gantry_test tests/gantry_test.cpp)
  target_link_libraries(gantry_test PRIVATE heavy_robot_core)
  target_compile_options(gantry_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME gantry_test COMMAND gantry_test)
endif()
