add_library(heavy_robot_core STATIC)
target_include_directories(heavy_robot_core PUBLIC
  ${PROJECT_SOURCE_DIR}/include
)
target_compile_definitions(heavy_robot_core PUBLIC _GNU_SOURCE)
target_compile_options(heavy_robot_core PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(heavy_robot_core PUBLIC
  posix_mailbox
  Threads::Threads
  m
)

add_subdirectory(algorithm)
add_subdirectory(config)
add_subdirectory(control)
add_subdirectory(diagnostics)
add_subdirectory(estimation)
add_subdirectory(ethercat)
add_subdirectory(gateway)
add_subdirectory(module)
add_subdirectory(runtime)
add_subdirectory(sensors)
add_subdirectory(task)
