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

include(CTest)
add_subdirectory(ipc)
add_subdirectory(src)
add_subdirectory(web)
add_subdirectory(app)
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
