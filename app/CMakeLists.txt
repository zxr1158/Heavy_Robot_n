add_executable(heavy_robot main.cpp)
target_link_libraries(heavy_robot PRIVATE heavy_robot_core)
target_compile_options(heavy_robot PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(heavy_robot PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
