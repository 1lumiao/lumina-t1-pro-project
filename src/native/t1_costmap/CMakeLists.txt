cmake_minimum_required(VERSION 3.16)
project(lumina_t1_costmap LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(lumina_t1_costmap SHARED dynamic_keepout.cpp)
target_compile_features(lumina_t1_costmap PRIVATE cxx_std_17)
ament_target_dependencies(lumina_t1_costmap nav2_costmap_2d nav_msgs pluginlib rclcpp)
