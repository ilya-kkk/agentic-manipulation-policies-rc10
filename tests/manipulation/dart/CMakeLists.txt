cmake_minimum_required(VERSION 3.16)
project(pgc_follower_offline LANGUAGES CXX)
find_package(DART 6 REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_executable(pgc_follower pgc_follower.cpp)
target_compile_features(pgc_follower PRIVATE cxx_std_17)
target_link_libraries(pgc_follower PRIVATE dart)
enable_testing()
add_test(NAME pgc_follower COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/run.py
                                   $<TARGET_FILE:pgc_follower>)

# Test the actuator mode actually used by gz_ros2_control's position interface.
add_executable(pgc_servo_recovery servo_recovery.cpp)
target_compile_features(pgc_servo_recovery PRIVATE cxx_std_17)
target_link_libraries(pgc_servo_recovery PRIVATE dart)
add_test(NAME pgc_servo_recovery COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/run_servo_recovery.py $<TARGET_FILE:pgc_servo_recovery>)

# Stock-library effort candidate, with the actual simulation controller gains.
add_executable(pgc_effort_trajectory effort_trajectory.cpp)
target_compile_features(pgc_effort_trajectory PRIVATE cxx_std_17)
target_link_libraries(pgc_effort_trajectory PRIVATE dart)
add_test(NAME pgc_effort_trajectory COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/run_effort_trajectory.py $<TARGET_FILE:pgc_effort_trajectory>)
