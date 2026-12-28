cmake_minimum_required(VERSION 3.16)
project(robot_manipulation_moveit LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)

# the planner, as a static library from its Rust crate (capi/)
set(CARGO_TARGET ${CMAKE_BINARY_DIR}/cargo)
set(CAPI_LIB ${CARGO_TARGET}/release/librobot_manipulation_capi.a)
file(GLOB_RECURSE RUST_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/capi/src/*.rs ${CMAKE_CURRENT_SOURCE_DIR}/../../src/*.rs)
add_custom_command(
  OUTPUT ${CAPI_LIB}
  COMMAND cargo build --release --manifest-path ${CMAKE_CURRENT_SOURCE_DIR}/capi/Cargo.toml --target-dir ${CARGO_TARGET}
  DEPENDS ${RUST_SOURCES} ${CMAKE_CURRENT_SOURCE_DIR}/capi/Cargo.toml
  COMMENT "cargo build robot_manipulation_capi")
add_custom_target(capi DEPENDS ${CAPI_LIB})

add_library(${PROJECT_NAME} SHARED src/planner_manager.cpp)
add_dependencies(${PROJECT_NAME} capi)
target_include_directories(${PROJECT_NAME} PRIVATE include)
target_link_libraries(${PROJECT_NAME} ${CAPI_LIB} dl pthread m
  moveit_core::moveit_planning_interface moveit_core::moveit_robot_state moveit_core::moveit_robot_trajectory
  moveit_core::moveit_planning_scene pluginlib::pluginlib rclcpp::rclcpp tf2_eigen::tf2_eigen)
target_link_options(${PROJECT_NAME} PRIVATE -Wl,--exclude-libs,ALL)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
pluginlib_export_plugin_description_file(moveit_core plugin.xml)
ament_package()
