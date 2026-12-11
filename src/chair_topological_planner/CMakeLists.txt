cmake_minimum_required(VERSION 3.8)
project(chair_topological_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O2 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_smac_planner REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED src/mode_aware_topological_planner.cpp src/route_graph.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs nav2_core nav2_costmap_2d nav2_smac_planner nav_msgs
  pluginlib rclcpp std_msgs tf2_ros tf2_geometry_msgs yaml_cpp_vendor)
target_link_libraries(${PROJECT_NAME} yaml-cpp)

pluginlib_export_plugin_description_file(nav2_core chair_topological_planner_plugins.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(FILES chair_topological_planner_plugins.xml DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  geometry_msgs nav2_core nav2_costmap_2d nav2_smac_planner nav_msgs
  pluginlib rclcpp std_msgs tf2_ros tf2_geometry_msgs yaml_cpp_vendor)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_route_graph test/test_route_graph.cpp src/route_graph.cpp)
  target_include_directories(test_route_graph PRIVATE include)
  target_compile_definitions(test_route_graph PRIVATE
    DEMO_GRAPH_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/demo_routes.yaml")
  ament_target_dependencies(test_route_graph geometry_msgs yaml_cpp_vendor)
  target_link_libraries(test_route_graph yaml-cpp)

  ament_add_gtest(test_unified_search test/test_unified_search.cpp src/route_graph.cpp)
  target_include_directories(test_unified_search PRIVATE include)
  target_compile_definitions(test_unified_search PRIVATE
    THREE_REGION_GRAPH_FILE="${CMAKE_CURRENT_SOURCE_DIR}/test/data/three_regions_two_macros.yaml")
  ament_target_dependencies(test_unified_search nav2_costmap_2d yaml_cpp_vendor)
  target_link_libraries(test_unified_search yaml-cpp)

  ament_add_gtest(test_plugin_discovery test/test_plugin_discovery.cpp)
  ament_target_dependencies(test_plugin_discovery nav2_core pluginlib)
endif()

ament_package()
