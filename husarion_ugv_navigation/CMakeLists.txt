cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(PACKAGE_DEPENDENCIES
    ament_cmake
    behaviortree_cpp
    lifecycle_msgs
    nav_msgs
    nav2_msgs
    rclcpp
    rclcpp_lifecycle
    std_msgs)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()

# Nav2 1.4 (Kilted) and newer put a nav2::LifecycleNode on the BT blackboard
find_package(nav2_ros_common QUIET)

# One internal target with the include directory and every dependency
add_library(${PROJECT_NAME}_common INTERFACE)
target_include_directories(
  ${PROJECT_NAME}_common
  INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>)
target_link_libraries(
  ${PROJECT_NAME}_common
  INTERFACE behaviortree_cpp::behaviortree_cpp
            ${lifecycle_msgs_TARGETS}
            ${nav_msgs_TARGETS}
            ${nav2_msgs_TARGETS}
            rclcpp::rclcpp
            rclcpp_lifecycle::rclcpp_lifecycle
            ${std_msgs_TARGETS})
if(nav2_ros_common_FOUND)
  target_link_libraries(${PROJECT_NAME}_common
                        INTERFACE nav2_ros_common::nav2_ros_common)
endif()

# Executables
add_executable(map_autosaver_node src/map_autosaver_main.cpp
                                  src/map_autosaver_node.cpp)
target_link_libraries(map_autosaver_node ${PROJECT_NAME}_common)

install(TARGETS map_autosaver_node DESTINATION lib/${PROJECT_NAME})

# BT plugins
add_library(is_estop SHARED src/plugins/condition/is_estop.cpp)
list(APPEND plugin_libs is_estop)

foreach(bt_plugin ${plugin_libs})
  target_link_libraries(${bt_plugin} ${PROJECT_NAME}_common)
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
endforeach()

install(
  TARGETS ${plugin_libs}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Rest of the files
install(DIRECTORY behavior_trees config launch map
        DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include DESTINATION include)

ament_export_libraries(${plugin_libs})
ament_export_dependencies(${PACKAGE_DEPENDENCIES})
ament_export_include_directories(include)

ament_package()
