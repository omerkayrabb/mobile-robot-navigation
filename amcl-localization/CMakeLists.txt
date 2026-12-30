cmake_minimum_required(VERSION 3.0.2)
project(hw3_omer_bekar)
find_package(catkin REQUIRED COMPONENTS
  rospy rosgraph actionlib actionlib_msgs std_msgs std_srvs geometry_msgs
  sensor_msgs nav_msgs move_base_msgs tf)
catkin_package()
catkin_install_python(PROGRAMS scripts/hw3_navigator.py scripts/hw3_logic.py scripts/hw3_explorer.py scripts/hw3_alignment.py scripts/hw3_scan_motion.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config tests DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS scripts/run_hw3.sh DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
