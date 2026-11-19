cmake_minimum_required(VERSION 3.8)
project(kortex_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ServoJ.msg"
  "msg/SpeedJ.msg"
  "msg/SendTorque.msg"
  "msg/RobotState.msg"
)

add_library(kortex_control STATIC
  src/joint_model.cpp
  src/servoj.cpp
  src/trajectory_sampler.cpp
)
target_include_directories(kortex_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_features(kortex_control PUBLIC cxx_std_17)
set_target_properties(kortex_control PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The vendored Kortex archive is Linux aarch64. The pure control library and
# its tests still build on other hosts.
set(KORTEX_BUILD_DRIVER OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(KORTEX_BUILD_DRIVER ON)
else()
  message(STATUS
    "Skipping kortex_driver on ${CMAKE_SYSTEM_NAME}/${CMAKE_SYSTEM_PROCESSOR}. "
    "libKortexApiCpp.a is Linux aarch64.")
endif()

if(KORTEX_BUILD_DRIVER)
  find_package(kortex_api REQUIRED)
  add_executable(kortex_driver
    src/kortex_driver_node.cpp
    src/hardware_client.cpp
  )
  target_compile_features(kortex_driver PUBLIC cxx_std_17)
  target_link_libraries(kortex_driver kortex_control kortex_api::kortex_api)
  ament_target_dependencies(kortex_driver
    builtin_interfaces
    control_msgs
    rclcpp
    rclcpp_action
    sensor_msgs
    std_srvs
  )
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(kortex_driver "${cpp_typesupport_target}")
  install(TARGETS kortex_driver DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_model test/test_joint_model.cpp)
  target_link_libraries(test_joint_model kortex_control)
  ament_add_gtest(test_servoj test/test_servoj.cpp)
  target_link_libraries(test_servoj kortex_control)
  ament_add_gtest(test_trajectory test/test_trajectory.cpp)
  target_link_libraries(test_trajectory kortex_control)
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/servoj_wrist_reciprocate.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
