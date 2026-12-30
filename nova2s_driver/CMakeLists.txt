cmake_minimum_required(VERSION 3.8)
project(nova2s_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(Threads REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/feedback.cpp
  src/dashboard.cpp
  src/servo_policy.cpp
  src/tcp_socket.cpp
  src/feedback_reader.cpp
  src/gap_reporter.cpp
  src/realtime.cpp
  src/dashboard_link.cpp
  src/config.cpp
  src/nova2s_system.cpp
  src/shared_link.cpp
  src/arm_fault.cpp
  src/nova2s_dashboard.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} hardware_interface pluginlib rclcpp rclcpp_lifecycle)
target_link_libraries(${PROJECT_NAME} Threads::Threads tinyxml2::tinyxml2)

pluginlib_export_plugin_description_file(hardware_interface nova2s_driver.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # Every test here runs without a robot: the controller is played by test/fake_nova2s.cpp
  # on 127.0.0.1. Nothing in the default test run opens a connection to a real arm.
  find_package(ament_cmake_gtest REQUIRED)

  add_library(fake_nova2s STATIC test/fake_nova2s.cpp)
  target_include_directories(fake_nova2s PUBLIC include test)
  target_link_libraries(fake_nova2s ${PROJECT_NAME} Threads::Threads)

  ament_add_gtest(test_feedback test/test_feedback.cpp)
  target_link_libraries(test_feedback ${PROJECT_NAME} fake_nova2s)

  ament_add_gtest(test_feedback_gap test/test_feedback_gap.cpp)
  target_link_libraries(test_feedback_gap ${PROJECT_NAME} fake_nova2s)

  ament_add_gtest(test_dashboard test/test_dashboard.cpp)
  target_link_libraries(test_dashboard ${PROJECT_NAME})

  ament_add_gtest(test_servo_policy test/test_servo_policy.cpp)
  target_link_libraries(test_servo_policy ${PROJECT_NAME})

  ament_add_gtest(test_config test/test_config.cpp)
  target_include_directories(test_config PRIVATE test)
  target_link_libraries(test_config ${PROJECT_NAME})

  ament_add_gtest(test_nova2s_system test/test_nova2s_system.cpp TIMEOUT 120)
  target_link_libraries(test_nova2s_system ${PROJECT_NAME} fake_nova2s)

  ament_add_gtest(test_nova2s_dashboard test/test_nova2s_dashboard.cpp TIMEOUT 120)
  target_link_libraries(test_nova2s_dashboard ${PROJECT_NAME} fake_nova2s)

  ament_add_gtest(test_reconnect test/test_reconnect.cpp TIMEOUT 120)
  target_link_libraries(test_reconnect ${PROJECT_NAME} fake_nova2s)

  ament_add_gtest(test_realtime test/test_realtime.cpp)
  target_link_libraries(test_realtime ${PROJECT_NAME} fake_nova2s)

  # The fake controller on its own, for running the whole bringup against it
  # (README "偽のコントローラで起動する"). Built with the tests, never installed.
  add_executable(fake_nova2s_server test/fake_nova2s_main.cpp)
  target_link_libraries(fake_nova2s_server fake_nova2s)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle tinyxml2_vendor TinyXML2)
ament_package()
