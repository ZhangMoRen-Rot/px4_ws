cmake_minimum_required(VERSION 3.5)
project(px4_practice)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(aruco_detector src/aruco-detector.cpp)
ament_target_dependencies(aruco_detector rclcpp sensor_msgs geometry_msgs tf2)
target_link_libraries(aruco_detector ${OpenCV_LIBS})
install(TARGETS aruco_detector DESTINATION lib/${PROJECT_NAME})

add_executable(odometry_reader src/odometry_reader.cpp)
ament_target_dependencies(odometry_reader rclcpp px4_msgs)

install(TARGETS odometry_reader
  DESTINATION lib/${PROJECT_NAME})

add_executable(odometry_reader_bad src/odometry_reader_bad.cpp)
ament_target_dependencies(odometry_reader_bad rclcpp px4_msgs)
install(TARGETS odometry_reader_bad DESTINATION lib/${PROJECT_NAME})

add_executable(offboard_takeoff src/offboard_takeoff.cpp)
ament_target_dependencies(offboard_takeoff rclcpp px4_msgs)
install(TARGETS offboard_takeoff DESTINATION lib/${PROJECT_NAME})

add_executable(square_route src/square_route.cpp)
ament_target_dependencies(square_route rclcpp px4_msgs)
install(TARGETS square_route DESTINATION lib/${PROJECT_NAME})

add_executable(sensor_carmer src/sensor_carmer.cpp)
ament_target_dependencies(sensor_carmer rclcpp sensor_msgs)
install(TARGETS sensor_carmer DESTINATION lib/${PROJECT_NAME})
add_executable(camera_sensor src/camera_sensor.cpp)
ament_target_dependencies(camera_sensor rclcpp sensor_msgs)
install(TARGETS camera_sensor DESTINATION lib/${PROJECT_NAME})

add_executable(tf_broadcaster src/tf_broadcaster.cpp)
ament_target_dependencies(tf_broadcaster rclcpp px4_msgs tf2_ros geometry_msgs)
install(TARGETS tf_broadcaster DESTINATION lib/${PROJECT_NAME})
add_executable(jitter_probe src/jitter_probe.cpp)
ament_target_dependencies(jitter_probe rclcpp)
install(TARGETS jitter_probe DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()