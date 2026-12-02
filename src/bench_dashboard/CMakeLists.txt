cmake_minimum_required(VERSION 3.10)
project(bench_dashboard)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS scripts/bench_dashboard_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY web DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
