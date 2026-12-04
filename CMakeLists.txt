cmake_minimum_required(VERSION 3.16)
project(vslam_keyframe_localization VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
  message(FATAL_ERROR "Use an out-of-source build: cmake -S . -B build")
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

include(GNUInstallDirs)
include(CTest)
option(VSLAM_ENABLE_ROS "Build the optional ROS1 localization node" OFF)
option(VSLAM_ENABLE_FBOW "Build live mapping with FBoW 0.0.1" ON)
option(VSLAM_WARNINGS_AS_ERRORS "Treat project compiler warnings as errors" OFF)
set(VSLAM_EUROC_MAV0_DIR "" CACHE PATH "EuRoC MH_01 mav0 path for dataset tests")
set(VSLAM_LOOP_TEST_VOCABULARY "" CACHE FILEPATH
  "Optional fixed vocabulary for synthetic loop adapter tests")

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs highgui freetype features2d calib3d video)
find_package(Pangolin REQUIRED)
find_package(OpenGL REQUIRED)
find_package(Ceres REQUIRED)
find_package(Qt5 5.12 REQUIRED COMPONENTS Widgets)
find_package(Threads REQUIRED)
if(VSLAM_ENABLE_FBOW)
  find_package(fbow REQUIRED CONFIG)
  if(NOT fbow_VERSION VERSION_EQUAL "0.0.1" OR NOT TARGET fbow::fbow)
    message(FATAL_ERROR "FBoW 0.0.1 must export the fbow::fbow target")
  endif()
else()
  set(fbow_FOUND FALSE)
endif()

add_library(vslam_demo_options INTERFACE)
target_compile_features(vslam_demo_options INTERFACE cxx_std_17)
target_include_directories(vslam_demo_options INTERFACE "${PROJECT_SOURCE_DIR}/include")
if(MSVC)
  target_compile_options(vslam_demo_options INTERFACE /W4)
else()
  target_compile_options(vslam_demo_options INTERFACE -Wall -Wextra -Wpedantic)
  if(VSLAM_WARNINGS_AS_ERRORS)
    target_compile_options(vslam_demo_options INTERFACE -Werror)
  endif()
endif()
add_library(vslam_geometry_viewer INTERFACE)
target_include_directories(vslam_geometry_viewer SYSTEM INTERFACE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vslam_geometry_viewer INTERFACE
  Eigen3::Eigen pango_display pango_opengl pango_windowing OpenGL::GL ${OpenCV_LIBS})
add_library(vslam_ceres INTERFACE)
target_include_directories(vslam_ceres SYSTEM INTERFACE ${CERES_INCLUDE_DIRS})
target_link_libraries(vslam_ceres INTERFACE Eigen3::Eigen ${CERES_LIBRARIES})

include(cmake/KeyframeTargets.cmake)
configure_file(data/vocabulary/orb_vocab.fbow data/vocabulary/orb_vocab.fbow COPYONLY)

if(VSLAM_ENABLE_ROS)
  find_package(catkin REQUIRED COMPONENTS
    roscpp sensor_msgs nav_msgs geometry_msgs cv_bridge image_transport tf2_ros)
  catkin_package(CATKIN_DEPENDS
    roscpp sensor_msgs nav_msgs geometry_msgs cv_bridge image_transport tf2_ros)
  target_compile_definitions(vslam_keyframe_localization PRIVATE VSLAM_WITH_ROS=1)
  target_include_directories(vslam_keyframe_localization SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(vslam_keyframe_localization PRIVATE ${catkin_LIBRARIES})
  add_custom_command(TARGET vslam_keyframe_localization POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory
      "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_BIN_DESTINATION}"
    COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:vslam_keyframe_localization>"
      "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_BIN_DESTINATION}/vslam_keyframe_localization")
  install(TARGETS vslam_keyframe_localization RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
else()
  install(TARGETS vslam_keyframe_localization RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
install(FILES data/vocabulary/orb_vocab.fbow
  DESTINATION "${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/vocabulary")

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

find_program(VSLAM_CLANG_FORMAT NAMES clang-format HINTS "$ENV{HOME}/.local/bin")
if(VSLAM_CLANG_FORMAT)
  file(GLOB_RECURSE PROJECT_FORMAT_FILES CONFIGURE_DEPENDS
    "${PROJECT_SOURCE_DIR}/src/*.cpp" "${PROJECT_SOURCE_DIR}/include/*.h"
    "${PROJECT_SOURCE_DIR}/tests/*.cpp" "${PROJECT_SOURCE_DIR}/tests/*.h")
  add_custom_target(format
    COMMAND ${VSLAM_CLANG_FORMAT} -style=file -i ${PROJECT_FORMAT_FILES}
    VERBATIM)
  add_custom_target(format-check
    COMMAND ${VSLAM_CLANG_FORMAT} -style=file --dry-run --Werror ${PROJECT_FORMAT_FILES}
    VERBATIM)
endif()
