set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

cmake_minimum_required(VERSION 3.10)
project(eagle-task)

option(BUILD_LEVEL1 "Build level1 lidar" ON)
option(BUILD_LEVEL2 "Build level2 lidar" ON)
option(BUILD_LEVEL3 "Build level3 lidar" ON)
option(BUILD_LEVEL4 "Build level4 lidar" ON)
option(BUILD_LEVEL5 "Build level5 lidar" ON)

set(CMAKE_CXX_STANDARD 17)
find_package(PCL 1.8 REQUIRED)

add_subdirectory(src)