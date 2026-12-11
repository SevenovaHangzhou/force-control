cmake_minimum_required(VERSION 3.16)
project(joint_torque_block_rt LANGUAGES CXX)

add_library(${PROJECT_NAME} INTERFACE)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(test_accumulator test/test_accumulator.cpp)
  target_link_libraries(test_accumulator PRIVATE ${PROJECT_NAME})
  add_test(NAME accumulator COMMAND test_accumulator)
endif()
