
# standalone tests that can run on the Mac without ROS
cmake_minimum_required(VERSION 3.16)
project(uam_runtime_tests LANGUAGES CXX)

# register tests with CTest
enable_testing()

# compile the real frame helpers into a small test executable
add_executable(runtime_tests runtime_test.cpp ../src/uam_px4/src/frame_conversions.cpp)

# use project headers directly without requiring an installed ROS overlay
target_include_directories(runtime_tests PRIVATE ../src/uam_core/include ../src/uam_px4/include)
target_compile_features(runtime_tests PRIVATE cxx_std_17)

# treat warnings as errors for this small numerical test target
target_compile_options(runtime_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)

# make the executable available through ctest
add_test(NAME runtime_contract COMMAND runtime_tests)
