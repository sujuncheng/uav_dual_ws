cmake_minimum_required(VERSION 3.0.2)
project(precision_mission)

find_package(catkin REQUIRED COMPONENTS
  precision_vision uav_client geometry_msgs sensor_msgs std_msgs std_srvs rospy mavros_msgs
)
catkin_python_setup()
catkin_package()
