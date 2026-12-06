cmake_minimum_required(VERSION 3.16)
project(pure_pursuit)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_FLAGS_DEBUG "-O0 -Wall -g -ggdb")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

find_package(ament_cmake REQUIRED)
find_package(common_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_package(Eigen3 REQUIRED)

include_directories(
  include
)

add_library(pure_pursuit_control_lib STATIC
  src/control/vehicle_command_encoder.cpp
  src/control/input_guard.cpp
)

target_link_libraries(pure_pursuit_control_lib
  common_msgs::common_msgs
  rclcpp::rclcpp
  std_msgs::std_msgs
)

add_executable(pure_pursuit_controller
  src/pure_pursuit_controller.cpp
  src/pure_pursuit_params.cpp
)

target_link_libraries(pure_pursuit_controller
  pure_pursuit_control_lib
  common_msgs::common_msgs
  diagnostic_updater::diagnostic_updater
  geometry_msgs::geometry_msgs
  nav_msgs::nav_msgs
  rclcpp::rclcpp
  std_msgs::std_msgs
  tf2::tf2
  tf2_eigen::tf2_eigen
  tf2_geometry_msgs::tf2_geometry_msgs
  Eigen3::Eigen
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(TARGETS
  pure_pursuit_controller
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pure_pursuit
    test/test_pure_pursuit.cpp
  )
  target_link_libraries(test_pure_pursuit
    pure_pursuit_control_lib
    common_msgs::common_msgs
    diagnostic_updater::diagnostic_updater
    geometry_msgs::geometry_msgs
    nav_msgs::nav_msgs
    rclcpp::rclcpp
    std_msgs::std_msgs
    tf2::tf2
    tf2_eigen::tf2_eigen
  )
  ament_add_gtest(test_steering_calibration
    test/test_steering_calibration.cpp
  )
  target_link_libraries(test_steering_calibration
    common_msgs::common_msgs
  )
  ament_add_gtest(test_interface_contract
    test/test_interface_contract.cpp
  )
  target_link_libraries(test_interface_contract
    common_msgs::common_msgs
  )
  ament_add_gtest(test_vehicle_command_codec
    test/test_vehicle_command_codec.cpp
  )
  target_link_libraries(test_vehicle_command_codec
    common_msgs::common_msgs
  )
  # #15：跨消息边界（物理量 → HuatVehicleCmd → 解码）的指令往返一致性
  ament_add_gtest(test_command_roundtrip
    test/test_command_roundtrip.cpp
  )
  target_link_libraries(test_command_roundtrip
    pure_pursuit_control_lib
    common_msgs::common_msgs
    rclcpp::rclcpp
  )
  # #24：ROS1→ROS2 语义差分合成夹具（纯 std 共用层；分类表见 docs/DEFECT_DIFFERENTIAL.md）
  ament_add_gtest(test_defect_differential
    test/test_defect_differential.cpp
  )
  target_link_libraries(test_defect_differential
    common_msgs::common_msgs
  )
  # #22：pp_core::ThrottleController（纯 std core，仅 gtest + 包内 include + common_msgs 手写头）
  ament_add_gtest(test_throttle_controller
    test/test_throttle_controller.cpp
  )
  target_link_libraries(test_throttle_controller
    common_msgs::common_msgs
  )
endif()

ament_export_dependencies(
  common_msgs
  diagnostic_updater
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
)

ament_package()
