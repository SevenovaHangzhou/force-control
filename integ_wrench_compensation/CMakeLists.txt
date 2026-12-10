cmake_minimum_required(VERSION 3.16)
project(integ_wrench_compensation VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot_system_interfaces REQUIRED)

add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)
add_library(wrench_node src/config.cpp src/node.cpp src/backend.cpp src/bias_record.cpp src/resources.cpp src/processing.cpp
  src/la77_recorder.cpp src/tool_model.cpp src/tool_dynamics.cpp)
target_compile_features(wrench_node PUBLIC cxx_std_17)
target_link_libraries(wrench_node PUBLIC Eigen3::Eigen tinyxml2::tinyxml2)
target_include_directories(wrench_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(wrench_node PUBLIC rclcpp rclcpp_lifecycle rcl_interfaces
  lifecycle_msgs geometry_msgs sensor_msgs control_msgs diagnostic_msgs std_srvs std_msgs robot_system_interfaces)
add_executable(wrench_dynamic_probe src/dynamic_probe.cpp)
target_link_libraries(wrench_dynamic_probe wrench_node)
add_executable(wrench_compensation_node src/main.cpp)
target_link_libraries(wrench_compensation_node wrench_node)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(test_wrench_node test/test_node.cpp
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=229)
  target_link_libraries(test_wrench_node wrench_node)
  ament_target_dependencies(test_wrench_node rosgraph_msgs)
  # 后端（W01–W05、W07、W08）的纯 C++ 测试：不启动节点，不需要 ROS 域。
  ament_add_gtest(test_wrench_backend test/test_backend.cpp)
  target_link_libraries(test_wrench_backend wrench_node)
  target_include_directories(test_wrench_backend PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures)
  target_compile_definitions(test_wrench_backend PRIVATE
    WRENCH_TEST_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures")
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME wrench_signal_shutdown
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_shutdown.py
      $<TARGET_FILE:wrench_compensation_node> ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/probe.yaml)
  set_tests_properties(wrench_signal_shutdown PROPERTIES TIMEOUT 30
    ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=230")
endif()

install(TARGETS wrench_node EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS wrench_compensation_node wrench_dynamic_probe DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md IMPLEMENTATION.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch tools DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 tinyxml2_vendor TinyXML2 rclcpp rclcpp_lifecycle rcl_interfaces lifecycle_msgs
  geometry_msgs sensor_msgs control_msgs diagnostic_msgs std_srvs std_msgs robot_system_interfaces)
ament_package()
