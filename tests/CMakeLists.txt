foreach(test IN ITEMS config friction head_handshake gantry head_latch head_slide imu pitch_stop yaw_settle motor_bus remote_wheel)
  add_executable(${test}_test ${test}_test.cpp)
  target_link_libraries(${test}_test PRIVATE heavy_robot_core)
  add_test(NAME ${test}_test COMMAND ${test}_test)
endforeach()
target_compile_options(gantry_test PRIVATE -Wall -Wextra -Wpedantic)

add_executable(yaw_sweep EXCLUDE_FROM_ALL yaw_sweep.cpp)
target_link_libraries(yaw_sweep PRIVATE heavy_robot_core)
