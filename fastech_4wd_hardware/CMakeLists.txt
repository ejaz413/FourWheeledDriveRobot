cmake_minimum_required(VERSION 3.8)
project(fastech_4wd_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

# ------------------------------------------------------------
# FASTECH Plus-E SDK paths
# Header and .so are both inside:
# include/fastech_4wd_hardware/Include/
# ------------------------------------------------------------
set(FASTECH_SDK_INCLUDE_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/include/fastech_4wd_hardware/Include"
  CACHE PATH "Path to FASTECH Plus-E SDK headers"
)

set(FASTECH_SDK_LIB_DIR
  "${FASTECH_SDK_INCLUDE_DIR}"
  CACHE PATH "Path to FASTECH Plus-E SDK library"
)

set(_FASTECH_LIB_SEARCH_DIRS
  "${FASTECH_SDK_LIB_DIR}"
  "${FASTECH_SDK_INCLUDE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/lib"
  "${CMAKE_CURRENT_SOURCE_DIR}/Lib"
)

find_library(EZIMOTIONPLUSE_LIB
  NAMES EziMOTIONPlusE
  PATHS ${_FASTECH_LIB_SEARCH_DIRS}
  NO_DEFAULT_PATH
)

if(NOT EZIMOTIONPLUSE_LIB)
  message(FATAL_ERROR
    "Could not find libEziMOTIONPlusE.so.\n"
    "Searched paths:\n"
    "  ${_FASTECH_LIB_SEARCH_DIRS}\n"
    "Expected location:\n"
    "  ${CMAKE_CURRENT_SOURCE_DIR}/include/fastech_4wd_hardware/Include/libEziMOTIONPlusE.so"
  )
endif()

# IMPORTANT:
# Runtime loader may need libEziMOTIONPlusE.so.1, not only libEziMOTIONPlusE.so.
# Therefore install every matching FASTECH runtime library file.
file(GLOB FASTECH_RUNTIME_LIBS
  "${FASTECH_SDK_LIB_DIR}/libEziMOTIONPlusE.so*"
)

if(NOT FASTECH_RUNTIME_LIBS)
  message(FATAL_ERROR
    "Could not find FASTECH runtime libraries: ${FASTECH_SDK_LIB_DIR}/libEziMOTIONPlusE.so*"
  )
endif()

message(STATUS "FASTECH include dir: ${FASTECH_SDK_INCLUDE_DIR}")
message(STATUS "FASTECH library: ${EZIMOTIONPLUSE_LIB}")
message(STATUS "FASTECH runtime libs: ${FASTECH_RUNTIME_LIBS}")

# ------------------------------------------------------------
# Build hardware plugin
# Single .cpp version
# ------------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  src/fastech_4wd_system.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Vendor FASTECH headers are only needed while compiling this plugin.
target_include_directories(${PROJECT_NAME}
  SYSTEM PRIVATE
    ${FASTECH_SDK_INCLUDE_DIR}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
)

# IMPORTANT:
# Use plain signature because ament_target_dependencies also uses plain signature.
target_link_libraries(${PROJECT_NAME}
  ${EZIMOTIONPLUSE_LIB}
)

# Runtime lookup:
# $ORIGIN means: search the same folder as libfastech_4wd_hardware.so
# This allows it to find libEziMOTIONPlusE.so.1 in install/.../lib after reboot.
set_target_properties(${PROJECT_NAME} PROPERTIES
  BUILD_RPATH "${FASTECH_SDK_LIB_DIR}"
  INSTALL_RPATH "\$ORIGIN;\$ORIGIN/../lib"
)

pluginlib_export_plugin_description_file(
  hardware_interface
  fastech_4wd_plugin.xml
)

# ------------------------------------------------------------
# Install
# ------------------------------------------------------------
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install ALL FASTECH runtime libraries:
# libEziMOTIONPlusE.so
# libEziMOTIONPlusE.so.1
# libEziMOTIONPlusE.so.1.0.5
install(
  FILES ${FASTECH_RUNTIME_LIBS}
  DESTINATION lib
)

install(
  FILES fastech_4wd_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config launch urdf resource
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

install(
  PROGRAMS
    scripts/four_wheel_teleop_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
)

ament_package()