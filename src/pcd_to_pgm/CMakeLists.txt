cmake_minimum_required(VERSION 3.0.2)
project(pcd_to_pgm)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  pcl_ros
  pcl_conversions
  nav_msgs
)

find_package(PCL 1.8 REQUIRED)
find_package(OpenCV REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(pcd_to_pgm_node src/pcd_to_pgm_node.cpp)
target_link_libraries(pcd_to_pgm_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
