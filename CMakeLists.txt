cmake_minimum_required(VERSION 3.0.2)
project(qti_robot_car_ctrl)

find_package(catkin REQUIRED COMPONENTS
    geometry_msgs
    roscpp
    rospy
    sensor_msgs
    serial
    std_msgs
)

catkin_package(
)

include_directories(
    ${catkin_INCLUDE_DIRS}
    include/${PROJECT_NAME}
)

add_executable(robot_car_node src/qti_robot_car_ctrl.cpp src/qti_robot_car_util.cpp)
target_link_libraries(robot_car_node ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
