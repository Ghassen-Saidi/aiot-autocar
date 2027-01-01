cmake_minimum_required(VERSION 3.8)
project(aiot_autocar_rviz_panel)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)
add_library(${PROJECT_NAME} SHARED src/control_panel.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
ament_target_dependencies(${PROJECT_NAME}
  pluginlib rviz_common rclcpp rclcpp_action geometry_msgs nav2_msgs)

pluginlib_export_plugin_description_file(rviz_common panel_plugins.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES panel_plugins.xml DESTINATION share/${PROJECT_NAME})
ament_package()
