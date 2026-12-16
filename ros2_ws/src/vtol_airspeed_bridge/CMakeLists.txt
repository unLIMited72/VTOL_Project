cmake_minimum_required(VERSION 3.8)
project(vtol_airspeed_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(actuator_msgs REQUIRED)

# -----------------------------
# Find Gazebo Transport library
# -----------------------------
set(GZ_TRANSPORT_TARGET "")
foreach(ver 15 14 13 12 11 10)
  if(NOT GZ_TRANSPORT_TARGET)
    pkg_check_modules(GZ_TRANSPORT_${ver} QUIET IMPORTED_TARGET gz-transport${ver})
    if(GZ_TRANSPORT_${ver}_FOUND)
      set(GZ_TRANSPORT_TARGET PkgConfig::GZ_TRANSPORT_${ver})
      message(STATUS "Found gz-transport${ver}")
    endif()
  endif()
endforeach()

if(NOT GZ_TRANSPORT_TARGET)
  message(FATAL_ERROR "Could not find a Gazebo Transport library via pkg-config (gz-transportXX).")
endif()

# ------------------------
# Find Gazebo msgs library
# ------------------------
set(GZ_MSGS_TARGET "")
foreach(ver 12 11 10 9 8 7)
  if(NOT GZ_MSGS_TARGET)
    pkg_check_modules(GZ_MSGS_${ver} QUIET IMPORTED_TARGET gz-msgs${ver})
    if(GZ_MSGS_${ver}_FOUND)
      set(GZ_MSGS_TARGET PkgConfig::GZ_MSGS_${ver})
      message(STATUS "Found gz-msgs${ver}")
    endif()
  endif()
endforeach()

if(NOT GZ_MSGS_TARGET)
  message(FATAL_ERROR "Could not find a Gazebo msgs library via pkg-config (gz-msgsXX).")
endif()

# -----------------------------------
# Existing airspeed bridge executable
# -----------------------------------
add_executable(vtol_airspeed_bridge_node
  src/vtol_airspeed_bridge.cpp
)

ament_target_dependencies(vtol_airspeed_bridge_node
  rclcpp
  std_msgs
)

target_link_libraries(vtol_airspeed_bridge_node
  ${GZ_TRANSPORT_TARGET}
  ${GZ_MSGS_TARGET}
)

# -----------------------------------
# New motor command bridge executable
# -----------------------------------
add_executable(vtol_motor_cmd_bridge_node
  src/vtol_motor_cmd_bridge.cpp
)

ament_target_dependencies(vtol_motor_cmd_bridge_node
  rclcpp
  std_msgs
  actuator_msgs
  sensor_msgs
)

install(TARGETS
  vtol_airspeed_bridge_node
  vtol_motor_cmd_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()