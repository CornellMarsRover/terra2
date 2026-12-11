cmake_minimum_required(VERSION 3.16)
project(terra_arm_sim LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
add_library(terra_arm_jog SHARED arm_jog.cpp)
target_compile_features(terra_arm_jog PRIVATE cxx_std_17)
set_target_properties(terra_arm_jog PROPERTIES CXX_VISIBILITY_PRESET hidden)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(terra_arm_jog PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS terra_arm_jog
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib)

set(arm_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../Full Rover Operator Sim/0596 arm")
install(PROGRAMS "${arm_dir}/arm_sim.py"
  DESTINATION lib/${PROJECT_NAME} RENAME arm_sim)
file(GLOB arm_modules "${arm_dir}/arm_sim_*.py")
install(FILES ${arm_modules} DESTINATION lib/${PROJECT_NAME})

ament_package()
