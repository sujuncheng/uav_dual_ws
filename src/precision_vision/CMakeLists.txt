cmake_minimum_required(VERSION 3.0.2)
project(precision_vision)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs std_msgs sensor_msgs rospy message_filters message_generation
)
catkin_python_setup()
add_message_files(FILES LandingTarget.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs geometry_msgs)

catkin_install_python(PROGRAMS
  scripts/vision_node.py scripts/detect_image.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch data DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
