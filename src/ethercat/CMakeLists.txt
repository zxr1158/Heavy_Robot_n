# IgH EtherCAT master (userspace library). Default install prefix is /usr/local.
find_path(ECRT_INCLUDE_DIR ecrt.h HINTS /usr/local/include /usr/include)
find_library(ETHERCAT_LIBRARY NAMES ethercat HINTS /usr/local/lib /usr/lib)
if(NOT ECRT_INCLUDE_DIR OR NOT ETHERCAT_LIBRARY)
  message(FATAL_ERROR
    "IgH EtherCAT master not found (ecrt.h / libethercat).\n"
    "Install IgH under /usr/local, or pass -DECRT_INCLUDE_DIR=... -DETHERCAT_LIBRARY=...")
endif()

target_include_directories(heavy_robot_core PUBLIC ${ECRT_INCLUDE_DIR})
target_link_libraries(heavy_robot_core PUBLIC ${ETHERCAT_LIBRARY})

target_sources(heavy_robot_core PRIVATE
  ethercat_master.cpp
  profile.cpp
)
