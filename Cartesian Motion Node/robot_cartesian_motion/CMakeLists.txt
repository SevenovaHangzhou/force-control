cmake_minimum_required(VERSION 3.8)
project(robot_cartesian_motion)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces_rolling_client REQUIRED)
pybind11_add_module(_rolling_sender src/rolling_python.cpp)
target_compile_features(_rolling_sender PRIVATE cxx_std_17)
ament_target_dependencies(_rolling_sender PUBLIC rclcpp robot_interfaces_rolling_client)
ament_get_python_install_dir(python_install_dir)
install(TARGETS _rolling_sender LIBRARY DESTINATION ${python_install_dir}/${PROJECT_NAME})

install(PROGRAMS scripts/cartesian_motion_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_rolling_preflight test/test_rolling_preflight.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_acceleration test/test_acceleration.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_motion test/test_motion.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_gateway test/test_gateway.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_action test/test_action.py TIMEOUT 60
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}"
    ENV "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=221")
endif()
ament_package()
