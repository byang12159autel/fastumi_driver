cmake_minimum_required(VERSION 3.0.2)
project(fastumi_viz)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  tf2_ros
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/odom_to_path.py
  scripts/tf_to_path.py
  scripts/tcp_tf_broadcaster.py
  scripts/pose_to_tf.py
  scripts/clamp_to_marker.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
