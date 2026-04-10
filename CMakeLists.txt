cmake_minimum_required(VERSION 3.8)
project(robot_controller_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)

include_directories(include)

# We only compile our own driver now - The SDK is gone.
add_executable(motor_driver src/motor_driver.cpp)

target_link_libraries(motor_driver Boost::system)

ament_target_dependencies(motor_driver
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_ros
)

install(TARGETS
  motor_driver
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
