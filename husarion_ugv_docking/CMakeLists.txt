cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_docking)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(PACKAGE_DEPENDENCIES
    ament_cmake
    behaviortree_ros2
    generate_parameter_library
    geometry_msgs
    husarion_ugv_manager
    husarion_ugv_msgs
    husarion_ugv_utils
    lifecycle_msgs
    nav2_msgs
    opennav_docking
    opennav_docking_core
    pluginlib
    rclcpp
    rclcpp_action
    rclcpp_lifecycle
    sensor_msgs
    std_srvs
    tf2
    tf2_geometry_msgs
    tf2_ros
    wibotic_msgs
    yaml-cpp)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()

# nav2_ros_common replaced nav2_util for the docking plugin API in Nav2 1.4
# (Kilted)
find_package(nav2_ros_common QUIET)
if(NOT nav2_ros_common_FOUND)
  find_package(nav2_util REQUIRED)
endif()

find_package(
  Python
  COMPONENTS Interpreter
  REQUIRED)

execute_process(COMMAND ${Python_EXECUTABLE} -m pip install moms_apriltag)

# One internal target with the include directory and every dependency
add_library(${PROJECT_NAME}_common INTERFACE)
target_include_directories(
  ${PROJECT_NAME}_common
  INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>
            # husarion_ugv_manager exports only its include directories
            ${husarion_ugv_manager_INCLUDE_DIRS})
target_link_libraries(
  ${PROJECT_NAME}_common
  INTERFACE behaviortree_ros2::behaviortree_ros2
            ${geometry_msgs_TARGETS}
            ${husarion_ugv_msgs_TARGETS}
            husarion_ugv_utils::husarion_ugv_utils
            ${lifecycle_msgs_TARGETS}
            ${nav2_msgs_TARGETS}
            pluginlib::pluginlib
            rclcpp::rclcpp
            rclcpp_action::rclcpp_action
            rclcpp_lifecycle::rclcpp_lifecycle
            ${sensor_msgs_TARGETS}
            ${std_srvs_TARGETS}
            tf2::tf2
            tf2_geometry_msgs::tf2_geometry_msgs
            tf2_ros::tf2_ros
            ${wibotic_msgs_TARGETS}
            yaml-cpp::yaml-cpp)

if(nav2_ros_common_FOUND)
  target_link_libraries(${PROJECT_NAME}_common
                        INTERFACE nav2_ros_common::nav2_ros_common)
else()
  target_link_libraries(${PROJECT_NAME}_common
                        INTERFACE nav2_util::nav2_util_core)
endif()

# opennav_docking exports CMake targets since Nav2 1.4; on Jazzy only libraries
# and include dirs
if(TARGET opennav_docking::pose_filter)
  target_link_libraries(
    ${PROJECT_NAME}_common INTERFACE opennav_docking::pose_filter
                                     opennav_docking_core::opennav_docking_core)
else()
  find_library(
    OPENNAV_DOCKING_POSE_FILTER_LIBRARY pose_filter
    HINTS ${opennav_docking_LIBRARY_DIRS} ${opennav_docking_DIR}/../../../lib
          REQUIRED)
  target_include_directories(
    ${PROJECT_NAME}_common INTERFACE ${opennav_docking_INCLUDE_DIRS}
                                     ${opennav_docking_core_INCLUDE_DIRS})
  target_link_libraries(${PROJECT_NAME}_common
                        INTERFACE ${OPENNAV_DOCKING_POSE_FILTER_LIBRARY})
endif()

pluginlib_export_plugin_description_file(opennav_docking_core plugin.xml)

add_library(charging_dock SHARED src/charging_dock.cpp)
target_link_libraries(charging_dock ${PROJECT_NAME}_common)

generate_parameter_library(docking_manager_parameters
                           src/docking_manager_parameters.yaml)

add_executable(docking_manager_node src/docking_manager_node_main.cpp
                                    src/docking_manager_node.cpp)
target_link_libraries(docking_manager_node ${PROJECT_NAME}_common
                      docking_manager_parameters)

add_executable(dock_pose_publisher src/dock_pose_publisher_node.cpp
                                   src/dock_pose_publisher_main.cpp)
target_link_libraries(dock_pose_publisher ${PROJECT_NAME}_common)

add_executable(dock_database_updater src/dock_database_updater_main.cpp
                                     src/dock_database_updater_node.cpp)
target_link_libraries(dock_database_updater ${PROJECT_NAME}_common)

add_executable(send_to_dock_node src/send_to_dock_node_main.cpp
                                 src/send_to_dock_node.cpp)
target_link_libraries(send_to_dock_node ${PROJECT_NAME}_common)

add_library(dock_robot_bt_node SHARED src/plugins/action/dock_robot_node.cpp)
list(APPEND plugin_libs dock_robot_bt_node)

add_library(undock_robot_bt_node SHARED
            src/plugins/action/undock_robot_node.cpp)
list(APPEND plugin_libs undock_robot_bt_node)

foreach(bt_plugin ${plugin_libs})
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
  target_link_libraries(${bt_plugin} ${PROJECT_NAME}_common)
endforeach()

install(TARGETS charging_dock ${plugin_libs} LIBRARY DESTINATION lib)

install(TARGETS docking_manager_node dock_pose_publisher dock_database_updater
                send_to_dock_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY behavior_trees config launch
        DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test_charging_dock
                  test/unit/test_charging_dock.cpp)
  target_link_libraries(${PROJECT_NAME}_test_charging_dock charging_dock)

  ament_add_gtest(
    ${PROJECT_NAME}_test_dock_robot_node
    test/unit/plugins/action/test_dock_robot_node.cpp
    src/plugins/action/dock_robot_node.cpp)
  list(APPEND plugin_tests ${PROJECT_NAME}_test_dock_robot_node)

  ament_add_gtest(
    ${PROJECT_NAME}_test_undock_robot_node
    test/unit/plugins/action/test_undock_robot_node.cpp
    src/plugins/action/undock_robot_node.cpp)
  list(APPEND plugin_tests ${PROJECT_NAME}_test_undock_robot_node)

  foreach(bt_node_test ${plugin_tests})
    target_include_directories(${bt_node_test}
                               PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
  endforeach()

  ament_add_gtest(${PROJECT_NAME}_test_tf2_utils test/unit/test_tf2_utils.cpp)
  list(APPEND plugin_tests ${PROJECT_NAME}_test_tf2_utils)

  ament_add_gtest(
    ${PROJECT_NAME}_test_dock_database_updater
    test/unit/test_dock_database_updater.cpp src/dock_database_updater_node.cpp)
  list(APPEND plugin_tests ${PROJECT_NAME}_test_dock_database_updater)

  ament_add_gtest(
    ${PROJECT_NAME}_test_send_to_dock_node test/unit/test_send_to_dock_node.cpp
    src/send_to_dock_node.cpp)
  list(APPEND plugin_tests ${PROJECT_NAME}_test_send_to_dock_node)

  foreach(test_target ${plugin_tests})
    target_link_libraries(${test_target} ${PROJECT_NAME}_common)
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_libraries(charging_dock)

ament_package()
