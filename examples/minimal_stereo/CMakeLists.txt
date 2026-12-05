cmake_minimum_required(VERSION 3.16)
project(tiger_vslam_minimal_stereo LANGUAGES CXX)

find_package(TigerVSLAM CONFIG REQUIRED)
add_executable(minimal_stereo main.cpp)
target_link_libraries(minimal_stereo PRIVATE TigerVSLAM::core)
