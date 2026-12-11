cmake_minimum_required(VERSION 3.14)
project(pose_error LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# Header-only library.
add_library(pose_error INTERFACE)
target_include_directories(pose_error INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pose_error INTERFACE Eigen3::Eigen)

install(DIRECTORY include/ DESTINATION include)

option(POSE_ERROR_BUILD_TESTS "Build the tests" ON)
if(POSE_ERROR_BUILD_TESTS)
  enable_testing()
  add_executable(test_pose_error tests/test_pose_error.cpp)
  target_link_libraries(test_pose_error PRIVATE pose_error)
  target_compile_options(test_pose_error PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME cpp_matches_python
           COMMAND test_pose_error ${CMAKE_CURRENT_SOURCE_DIR}/tests/cases.csv)
endif()
