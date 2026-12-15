cmake_minimum_required(VERSION 3.16)
project(integ_surface_alignment VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)

add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)
add_library(alignment_core src/core.cpp src/forward.cpp)
target_compile_features(alignment_core PUBLIC cxx_std_17)
target_include_directories(alignment_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(alignment_core PUBLIC Eigen3::Eigen)

add_library(alignment_node src/node.cpp src/config.cpp)
target_compile_features(alignment_node PUBLIC cxx_std_17)
target_link_libraries(alignment_node PUBLIC alignment_core)
ament_target_dependencies(alignment_node PUBLIC rclcpp rclcpp_lifecycle rcl_interfaces
  lifecycle_msgs geometry_msgs diagnostic_msgs std_srvs)
add_executable(surface_alignment_node src/main.cpp)
target_link_libraries(surface_alignment_node alignment_node)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(test_alignment_core test/test_core.cpp)
  target_link_libraries(test_alignment_core alignment_core)
  ament_add_gtest(test_forward_framework test/test_forward.cpp)
  target_link_libraries(test_forward_framework alignment_core)
  ament_add_gtest(test_rpz test/test_rpz.cpp)
  target_link_libraries(test_rpz alignment_core)
  ament_add_gtest(test_alignment_node test/test_node.cpp
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=225)
  target_link_libraries(test_alignment_node alignment_node)
  ament_target_dependencies(test_alignment_node rosgraph_msgs)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME alignment_signal_shutdown
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_shutdown.py
      $<TARGET_FILE:surface_alignment_node> ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/synthetic.yaml)
  set_tests_properties(alignment_signal_shutdown PROPERTIES TIMEOUT 30
    ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=226")
  add_test(NAME actual_cup_pose_tf
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_actual_pose.py)
  set_tests_properties(actual_cup_pose_tf PROPERTIES TIMEOUT 15
    ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=227")
endif()

install(TARGETS alignment_core alignment_node EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS surface_alignment_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/actual_cup_pose DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle rcl_interfaces lifecycle_msgs
  geometry_msgs diagnostic_msgs std_srvs Eigen3)
ament_package()
