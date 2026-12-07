cmake_minimum_required(VERSION 3.0.2)
project(charuco_utils)

find_package(catkin REQUIRED COMPONENTS
  apl_msgs cv_bridge image_geometry rospy sensor_msgs tf
)

catkin_python_setup()

catkin_package(CATKIN_DEPENDS
  apl_msgs cv_bridge image_geometry rospy sensor_msgs tf
)

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
catkin_install_python(PROGRAMS
  scripts/publish_detections.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
