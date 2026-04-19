cmake_minimum_required(VERSION 3.10)
project(det_maker)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)
add_definitions(-DAPI_EXPORTS)

include_directories("/usr/include/eigen3")

find_package(OpenCV REQUIRED)
find_library(APRILTAG_LIBRARY apriltag REQUIRED)
find_package(catkin REQUIRED COMPONENTS
    gazebo_msgs
    roscpp
    rospy
    std_msgs
    mavros_msgs
    geometry_msgs
    nav_msgs
    sensor_msgs
    image_transport
    cv_bridge
    tf2
    tf2_geometry_msgs
    roslib
)
find_package(realsense2 QUIET)

if(realsense2_FOUND)
    message(STATUS "RealSense2 SDK found; enabling RealSense camera backend.")
else()
    message(WARNING "RealSense2 SDK not found; building without RealSense camera backend.")
endif()

catkin_package(
    CATKIN_DEPENDS gazebo_msgs roscpp rospy std_msgs mavros_msgs geometry_msgs nav_msgs sensor_msgs image_transport cv_bridge tf2 tf2_geometry_msgs roslib
)

include_directories(
    ${OpenCV_INCLUDE_DIRS}
    ${catkin_INCLUDE_DIRS}
    ${PROJECT_SOURCE_DIR}/aruco/include
    ${PROJECT_SOURCE_DIR}/bytetrack/include
    ${PROJECT_SOURCE_DIR}/include
)

if(realsense2_FOUND)
    include_directories(${realsense2_INCLUDE_DIR})
endif()

file(GLOB_RECURSE ARUCO_SOURCES
    ${PROJECT_SOURCE_DIR}/aruco/src/*.cpp
)
file(GLOB_RECURSE BYTETRACK_SOURCES
    ${PROJECT_SOURCE_DIR}/bytetrack/src/*.cpp
)

set(MAIN_SOURCE
    ${PROJECT_SOURCE_DIR}/src/main.cpp
    ${PROJECT_SOURCE_DIR}/src/camera.cpp
    ${PROJECT_SOURCE_DIR}/src/autonomy_state_machine.cpp
    ${PROJECT_SOURCE_DIR}/src/landing_vision_pipeline.cpp
    ${PROJECT_SOURCE_DIR}/src/small_marker_descent_state_machine.cpp
    ${PROJECT_SOURCE_DIR}/src/search_pattern.cpp
)

add_executable(det_maker_node
    ${MAIN_SOURCE}
    ${ARUCO_SOURCES}
    ${BYTETRACK_SOURCES}
)

if(realsense2_FOUND)
    target_compile_definitions(det_maker_node PRIVATE HAVE_REALSENSE2)
endif()

target_link_libraries(det_maker_node
    ${OpenCV_LIBS}
    ${catkin_LIBRARIES}
    ${APRILTAG_LIBRARY}
)

if(realsense2_FOUND)
    target_link_libraries(det_maker_node ${realsense2_LIBRARY})
endif()

catkin_install_python(PROGRAMS
    scripts/debug1.py
    scripts/debug_view.py
    scripts/launch_debug_terminals.py
    scripts/mission_publish.py
    scripts/plot_tracking.py
    scripts/publish_gazebo_vision_pose.py
    scripts/sim_rc.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
