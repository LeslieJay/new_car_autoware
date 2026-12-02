cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_path_static_obstacle_avoidance_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_path_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/executing_path_recovery.cpp
  src/recovery_adapter.cpp
  src/scene.cpp
  src/debug.cpp
  src/utils.cpp
  src/manager.cpp
  src/shift_line_generator.cpp
)

if(BUILD_TESTING)
  ament_add_gtest(test_recovery_geometry test/test_recovery_geometry.cpp)
  target_link_libraries(test_recovery_geometry ${PROJECT_NAME})

  ament_add_gtest(test_executing_path_recovery test/test_executing_path_recovery.cpp)
  target_link_libraries(test_executing_path_recovery ${PROJECT_NAME})

  ament_add_gtest(test_static_object_confirmation test/test_static_object_confirmation.cpp)
  target_include_directories(test_static_object_confirmation PRIVATE include)

  ament_add_ros_isolated_gmock(test_${PROJECT_NAME}
    test/test_utils.cpp
    test/test_behavior_path_planner_node_interface.cpp
    test/test_planning_factor.cpp
  )

  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}
  )

  target_include_directories(test_${PROJECT_NAME} PRIVATE src)
endif()

ament_auto_package(INSTALL_TO_SHARE config test_data)
