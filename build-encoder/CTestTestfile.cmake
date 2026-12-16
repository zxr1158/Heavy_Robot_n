# CMake generated Testfile for 
# Source directory: /home/nuc/igh-ecat/Heavy_Robot
# Build directory: /home/nuc/igh-ecat/Heavy_Robot/build-encoder
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(imu_test "/home/nuc/igh-ecat/Heavy_Robot/build-encoder/imu_test")
set_tests_properties(imu_test PROPERTIES  _BACKTRACE_TRIPLES "/home/nuc/igh-ecat/Heavy_Robot/CMakeLists.txt;92;add_test;/home/nuc/igh-ecat/Heavy_Robot/CMakeLists.txt;0;")
add_test(gantry_test "/home/nuc/igh-ecat/Heavy_Robot/build-encoder/gantry_test")
set_tests_properties(gantry_test PROPERTIES  _BACKTRACE_TRIPLES "/home/nuc/igh-ecat/Heavy_Robot/CMakeLists.txt;97;add_test;/home/nuc/igh-ecat/Heavy_Robot/CMakeLists.txt;0;")
subdirs("ipc")
