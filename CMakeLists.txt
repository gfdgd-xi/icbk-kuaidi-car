cmake_minimum_required(VERSION 3.8)
project(kuaidi_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/XiaDan.srv"
  DEPENDENCIES geometry_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

ament_package()
add_executable(xiadan src/xiadan.cpp)
add_executable(robot src/robot.cpp)
add_executable(client src/client.cpp)
ament_target_dependencies(xiadan rclcpp tf2_ros example_interfaces tf2 tf2_geometry_msgs nav_msgs)
ament_target_dependencies(robot rclcpp tf2_ros example_interfaces tf2 tf2_geometry_msgs nav_msgs)
ament_target_dependencies(client rclcpp tf2_ros example_interfaces tf2 tf2_geometry_msgs nav_msgs)
target_link_libraries(xiadan "${cpp_typesupport_target}")
target_link_libraries(client "${cpp_typesupport_target}")
install(TARGETS
  xiadan
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES
  kuaidi.rviz
  DESTINATION share/${PROJECT_NAME}/rviz
)
install(TARGETS
  robot
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  client
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)