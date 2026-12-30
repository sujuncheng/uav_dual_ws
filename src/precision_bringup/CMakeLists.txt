cmake_minimum_required(VERSION 3.0.2)
project(precision_bringup)
find_package(catkin REQUIRED COMPONENTS precision_vision precision_mission rospy)
catkin_package()
catkin_install_python(PROGRAMS scripts/peripherals.py scripts/dual_image_view.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch models worlds DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
