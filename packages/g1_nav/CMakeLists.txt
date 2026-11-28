cmake_minimum_required(VERSION 3.8)
project(g1_nav)
set(CMAKE_CXX_STANDARD 17)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(dependencies rclcpp rclcpp_lifecycle behaviortree_cpp_v3 geometry_msgs nav_msgs std_msgs
  visualization_msgs tf2_ros tf2_geometry_msgs nav2_core nav2_costmap_2d nav2_util pluginlib)
find_package(ament_cmake REQUIRED)
foreach(dependency ${dependencies})
  find_package(${dependency} REQUIRED)
endforeach()

# One plugin library; bt_navigator loads it by name (see shared/nav/full.yaml).
add_library(g1_nav_bt_nodes SHARED src/bt_nodes.cpp)
ament_target_dependencies(g1_nav_bt_nodes ${dependencies})
target_compile_definitions(g1_nav_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

# The local controller, loaded by controller_server through pluginlib.
add_library(g1_nav_controller SHARED src/centring_controller.cpp)
ament_target_dependencies(g1_nav_controller ${dependencies})
pluginlib_export_plugin_description_file(nav2_core controller_plugin.xml)

install(TARGETS g1_nav_bt_nodes g1_nav_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_libraries(g1_nav_bt_nodes g1_nav_controller)
ament_export_dependencies(${dependencies})
ament_package()
