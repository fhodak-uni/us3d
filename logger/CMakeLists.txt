cmake_minimum_required(VERSION 3.10)
project(franka_tools CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Franka REQUIRED)
find_package(Threads REQUIRED)

# read-only pose logger (use while guiding the robot by hand)
# build:  mkdir -p build && cd build && cmake .. && make
add_executable(franka_logger franka_logger.cpp)
target_link_libraries(franka_logger Franka::Franka Threads::Threads)
