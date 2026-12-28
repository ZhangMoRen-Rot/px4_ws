cmake_minimum_required(VERSION 3.5)
project(px4_try)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(mini_circle
  src/mini_circle.cpp
  src/mini_circle_node.cpp
  src/vision_servo.cpp
  src/mission_controller.cpp
  src/safety_policy.cpp
)
target_include_directories(mini_circle PRIVATE include)
ament_target_dependencies(mini_circle rclcpp rcl_interfaces sensor_msgs geometry_msgs tf2_ros tf2_geometry_msgs px4_msgs)
install(TARGETS mini_circle DESTINATION lib/${PROJECT_NAME})

add_executable(aruco_detector
  src/aruco_detector.cpp
  third_party/aruco2/aruco2.cpp
  third_party/aruco2/aruco2_fractal.cpp
  third_party/aruco2/aruco_dictionary.cpp
  third_party/aruco2/opencl_kernels_aruco2.cpp
)
target_include_directories(aruco_detector PRIVATE third_party/aruco2)
set_target_properties(aruco_detector PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
ament_target_dependencies(aruco_detector rclcpp sensor_msgs geometry_msgs tf2)
target_link_libraries(aruco_detector ${OpenCV_LIBS})
install(TARGETS aruco_detector DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_state_machines
    test/test_state_machines.cpp
    src/flight_state_machine.cpp
    src/mission_state_machine.cpp
  )
  target_include_directories(test_state_machines PRIVATE include)

  ament_add_gtest(test_mission_controller
    test/test_mission_controller.cpp
    src/mission_controller.cpp
    src/vision_servo.cpp
    src/safety_policy.cpp
  )
  target_include_directories(test_mission_controller PRIVATE include)

  ament_add_gtest(test_safety_policy
    test/test_safety_policy.cpp
    src/safety_policy.cpp
  )
  target_include_directories(test_safety_policy PRIVATE include)
endif()

ament_package()
