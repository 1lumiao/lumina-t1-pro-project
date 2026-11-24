cmake_minimum_required(VERSION 3.16)
project(lumina_t1_costmap LANGUAGES CXX)

set(FACTORY_ROOT "/robot/software/algorithm")
set(FACTORY_COSTMAP "${FACTORY_ROOT}/nav2_costmap_2d")
find_package(nav2_msgs REQUIRED PATHS "${FACTORY_ROOT}/nav2_msgs" NO_DEFAULT_PATH)
find_package(ament_cmake REQUIRED)
find_package(bondcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(lumina_t1_costmap SHARED dynamic_keepout.cpp)
add_executable(check_lumina_plugin check_plugin.cpp)

foreach(target lumina_t1_costmap check_lumina_plugin)
  target_compile_features(${target} PRIVATE cxx_std_17)
  target_include_directories(${target} PRIVATE
    "${FACTORY_COSTMAP}/include"
    "${FACTORY_ROOT}/nav2_util/include"
    "${FACTORY_ROOT}/algorithm_common/include"
    "${LUMINA_SDK_INCLUDE}"
    "${LUMINA_SDK_INCLUDE}/aarch64-linux-gnu")
  ament_target_dependencies(${target} PUBLIC bondcpp nav2_msgs nav_msgs pluginlib rclcpp rclcpp_lifecycle tf2_ros)
  target_link_libraries(${target} PUBLIC "${FACTORY_COSTMAP}/lib/libnav2_costmap_2d_core.so")
endforeach()

set(LUMINA_DWB_PACKAGE "" CACHE STRING "Package exporting the installed DWB critic headers")
if(LUMINA_DWB_PACKAGE)
  find_package(map_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)
  set(FACTORY_DWB "${FACTORY_ROOT}/${LUMINA_DWB_PACKAGE}")
  add_library(lumina_t1_footprint_critic SHARED footprint_critic.cpp)
  add_executable(check_lumina_footprint check_plugin.cpp)
  target_compile_definitions(check_lumina_footprint PRIVATE LUMINA_CHECK_DWB=1)
  foreach(target lumina_t1_footprint_critic check_lumina_footprint)
    target_compile_features(${target} PRIVATE cxx_std_17)
    target_include_directories(${target} PRIVATE
      "${FACTORY_DWB}/include"
      "${FACTORY_DWB}/include/${LUMINA_DWB_PACKAGE}"
      "${FACTORY_COSTMAP}/include"
      "${FACTORY_ROOT}/nav2_core/include"
      "${FACTORY_ROOT}/nav2_util/include"
      "${FACTORY_ROOT}/nav_2d_msgs/include"
      "${FACTORY_ROOT}/nav_2d_msgs/include/nav_2d_msgs"
      "${FACTORY_ROOT}/algorithm_common/include"
      "${LUMINA_SDK_INCLUDE}"
      "${LUMINA_SDK_INCLUDE}/aarch64-linux-gnu")
    ament_target_dependencies(${target} PUBLIC bondcpp map_msgs nav2_msgs nav_msgs pluginlib
      rclcpp rclcpp_lifecycle sensor_msgs tf2_geometry_msgs tf2_ros)
    target_link_libraries(${target} PUBLIC "${FACTORY_COSTMAP}/lib/libnav2_costmap_2d_core.so"
      "${FACTORY_DWB}/lib/libdwb_core.so")
  endforeach()
endif()
