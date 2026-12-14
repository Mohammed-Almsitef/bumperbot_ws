cmake_minimum_required(VERSION 3.20)
project(bumperbot_cpp_examples)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# On Jazzy you can also write: ament_target_dependencies(simple_publisher rclcpp std_msgs)
# Newer distros (Kilted, Lyrical) removed it, so we link the targets directly.
add_executable(simple_publisher src/simple_publisher.cpp)
target_link_libraries(simple_publisher rclcpp::rclcpp ${std_msgs_TARGETS})

add_executable(simple_subscriber src/simple_subscriber.cpp)
target_link_libraries(simple_subscriber rclcpp::rclcpp ${std_msgs_TARGETS})

add_executable(simple_parameter src/simple_parameter.cpp)
target_link_libraries(simple_parameter rclcpp::rclcpp ${rcl_interfaces_TARGETS})

install(TARGETS
  simple_publisher
  simple_subscriber
  simple_parameter
  DESTINATION lib/${PROJECT_NAME}
)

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

ament_package()
