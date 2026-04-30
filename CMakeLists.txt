cmake_minimum_required(VERSION 3.16.3)

project(sp_vision_25)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(hikcamera REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmcs_description REQUIRED)
find_package(rmcs_executor REQUIRED)
find_package(rmcs_msgs REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenVINO QUIET COMPONENTS Runtime)

set(SP_VISION_25_TARGET_ARCH "${RMCS_TARGET_ARCH}")
if(NOT SP_VISION_25_TARGET_ARCH)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(SP_VISION_25_TARGET_ARCH arm64)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
    set(SP_VISION_25_TARGET_ARCH amd64)
  endif()
endif()

set(SP_VISION_25_WITH_OPENVINO ${OpenVINO_FOUND})
if(NOT SP_VISION_25_WITH_OPENVINO)
  if(SP_VISION_25_TARGET_ARCH STREQUAL "arm64")
    message(WARNING "OpenVINO was not found for arm64; building inert sp_vision_25 bridge stubs")
  else()
    message(FATAL_ERROR "OpenVINO was not found. Install OpenVINO or set OpenVINO_DIR.")
  endif()
endif()

include(GNUInstallDirs)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})

if(SP_VISION_25_WITH_OPENVINO)
  add_subdirectory(tools)
  add_subdirectory(io)
  add_subdirectory(tasks/auto_aim)
  add_subdirectory(tasks/omniperception)
endif()

set(SP_VISION_25_SOURCES)
set(SP_VISION_25_OBJECTS)
if(SP_VISION_25_WITH_OPENVINO)
  list(APPEND SP_VISION_25_SOURCES
    src/sp_vision_bridge.cpp
    src/sp_vision_response_test_bridge.cpp
  )
  list(APPEND SP_VISION_25_OBJECTS
    $<TARGET_OBJECTS:tools>
    $<TARGET_OBJECTS:auto_aim>
    $<TARGET_OBJECTS:omniperception>
  )
else()
  list(APPEND SP_VISION_25_SOURCES src/sp_vision_bridge_unavailable.cpp)
endif()

add_library(
  ${PROJECT_NAME}
  SHARED
  ${SP_VISION_25_SOURCES}
  ${SP_VISION_25_OBJECTS}
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}>
)

if(SP_VISION_25_WITH_OPENVINO)
  target_link_libraries(
    ${PROJECT_NAME}
    sp_vision_25_io
    fmt::fmt
    spdlog::spdlog
    yaml-cpp
    openvino::runtime
    tinympcstatic
    ${OpenCV_LIBS}
  )
else()
  target_link_libraries(${PROJECT_NAME} Eigen3::Eigen)
endif()

ament_target_dependencies(
  ${PROJECT_NAME}
  ament_index_cpp
  pluginlib
  rclcpp
  rmcs_description
  rmcs_executor
  rmcs_msgs
)

pluginlib_export_plugin_description_file(rmcs_executor plugins.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(
  DIRECTORY assets configs
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY io tasks tools
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}
  FILES_MATCHING
  PATTERN "*.h"
  PATTERN "*.hpp"
)

install(FILES readme.md DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME})
ament_export_dependencies(
  Eigen3
  ament_index_cpp
  pluginlib
  rclcpp
  rmcs_description
  rmcs_executor
  rmcs_msgs
)
if(SP_VISION_25_WITH_OPENVINO)
  ament_export_dependencies(
    OpenCV
    OpenVINO
    fmt
    hikcamera
    spdlog
    yaml-cpp
  )
endif()

ament_package()
