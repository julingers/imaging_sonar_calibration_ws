cmake_minimum_required(VERSION 3.10.0)
project(apl_msgs)

# NOTE This is a hybrid ROS1/ROS2 package.
# As it contains only messages (and one trivial ROS1 node),
# this is not too arduous

find_package(ros_environment REQUIRED)
set(ROS_VERSION $ENV{ROS_VERSION})

set(MSG_FILES
  Adc.msg
  CharucoDetection.msg
  Ctd.msg
  DissolvedOxygen.msg
  Float32Stamped.msg
  Int16Stamped.msg
  JointPositionCommand.msg
  LeakDetection.msg
  LeakVoltage.msg
  LightBrightness.msg
  SetLightLevel.msg
  IncrementLightLevel.msg
  PowerCommand.msg
  PowerStatus.msg
  RawData.msg
  SeapointTurbidity.msg
  StringStamped.msg
  UInt16Stamped.msg
)

if(${ROS_VERSION} EQUAL 2)

  find_package(ament_cmake REQUIRED)
  find_package(rclpy REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(std_msgs REQUIRED)

  # Append "msg/" to each message file
  set(ROS2_MSG_FILES "")
  foreach(MSG_FILE ${MSG_FILES})
    list(APPEND ROS2_MSG_FILES "msg/${MSG_FILE}")
  endforeach()

  rosidl_generate_interfaces(${PROJECT_NAME}
    ${ROS2_MSG_FILES}
    DEPENDENCIES
      std_msgs
  )

  ament_export_dependencies(
      rclpy
      rosidl_default_runtime
      std_msgs
  )
  ament_package()

elseif(${ROS_VERSION} EQUAL 1)

  find_package(catkin REQUIRED COMPONENTS
      genmypy
      message_generation
      rospy
      std_msgs
  )

  add_message_files(
    FILES
      ${MSG_FILES}
  )

  generate_messages(
    DEPENDENCIES
      std_msgs
  )

  catkin_package(
    CATKIN_DEPENDS
      genmypy
      message_runtime
      rospy
      std_msgs
  )

  catkin_install_python(
    PROGRAMS nodes/echo_raw_data
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )

endif()
