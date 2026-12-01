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
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ServoJ.msg"
  "msg/ServoL.msg"
  "msg/SpeedJ.msg"
  "msg/SendTorque.msg"
  "msg/RobotState.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

# eigenpy (a Pinocchio dependency) changes PYTHON_SOABI to include a leading
# dot. Generate ROS Python types first so their extension names remain importable.
find_package(pinocchio REQUIRED)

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

add_library(kortex_cartesian STATIC
  src/arm_model.cpp
  src/cartesian_impedance_controller.cpp
  src/cartesian_control.cpp
  src/ee_force_estimator.cpp
)
target_include_directories(kortex_cartesian PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(kortex_cartesian PUBLIC cxx_std_17)
target_link_libraries(kortex_cartesian PUBLIC kortex_control pinocchio::pinocchio)
set_target_properties(kortex_cartesian PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(ee_force_estimator src/ee_force_estimator_node.cpp)
target_compile_features(ee_force_estimator PUBLIC cxx_std_17)
target_link_libraries(ee_force_estimator kortex_cartesian)
ament_target_dependencies(ee_force_estimator
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
)
install(TARGETS ee_force_estimator DESTINATION lib/${PROJECT_NAME})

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
  target_link_libraries(kortex_driver kortex_control kortex_cartesian kortex_api::kortex_api)
  ament_target_dependencies(kortex_driver
    builtin_interfaces
    control_msgs
    rclcpp
    rcl_interfaces
    rclcpp_action
    sensor_msgs
    std_srvs
    std_msgs
    geometry_msgs
    diagnostic_msgs
    ament_index_cpp
  )
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(kortex_driver "${cpp_typesupport_target}")
  install(TARGETS kortex_driver DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_test(test_ros_interfaces
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${PYTHON_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_ros_interfaces.py")
  ament_add_gtest(test_joint_model test/test_joint_model.cpp)
  target_link_libraries(test_joint_model kortex_control)
  ament_add_gtest(test_servoj test/test_servoj.cpp)
  target_link_libraries(test_servoj kortex_control)
  ament_add_gtest(test_trajectory test/test_trajectory.cpp)
  target_link_libraries(test_trajectory kortex_control)
  foreach(test_name test_cartesian_impedance_controller test_cartesian_control test_ee_force_estimator)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_compile_definitions(${test_name} PRIVATE
      TEST_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/urdf/gen3_2f85.urdf"
      TEST_GEN3_ONLY_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../kortex_description/robots/gen3_only.urdf")
    target_link_libraries(${test_name} kortex_cartesian)
  endforeach()
endif()

install(DIRECTORY launch config urdf docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE-APACHE-2.0 NOTICE DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/servoj_wrist_reciprocate.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
