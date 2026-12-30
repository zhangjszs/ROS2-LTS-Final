cmake_minimum_required(VERSION 3.16)
project(skidpad_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(common_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree)

include_directories(include ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_core
  src/skidpad_planner_node.cpp src/icp_apf_planner.cpp
)
target_link_libraries(${PROJECT_NAME}_core
  common_msgs::common_msgs
  geometry_msgs::geometry_msgs
  rclcpp::rclcpp
  std_msgs::std_msgs
  ${PCL_LIBRARIES}
)

add_executable(${PROJECT_NAME}
  src/main.cpp
)
target_link_libraries(${PROJECT_NAME}
  ${PROJECT_NAME}_core
)

install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_icp_apf_planner test/test_icp_apf_planner.cpp)
  target_link_libraries(test_icp_apf_planner ${PROJECT_NAME}_core)

  ament_add_gtest(test_centerline_core test/test_centerline_core.cpp)

  ament_add_gtest(test_circle_centerline_core test/test_circle_centerline_core.cpp)

  # #95：走廊中线几何核（相位感知单圆 / 点序单调 / 路径锚自车）——纯 std
  ament_add_gtest(test_corridor_core test/test_corridor_core.cpp)

  # #95：走廊瓣模型核（同心双壁 / 相位感知消歧 / 弧切向一致）——纯 std
  ament_add_gtest(test_corridor_model test/test_corridor_model.cpp)

  # 当前 ROS1 的限时复用和本帧观测判定
  ament_add_gtest(test_path_reuse test/test_path_reuse.cpp)
endif()

ament_package()
