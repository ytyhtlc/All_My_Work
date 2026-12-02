cmake_minimum_required(VERSION 3.10)
project(rm_hw_bench_bringup)

find_package(catkin REQUIRED)

catkin_package()

install(DIRECTORY config launch urdf
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
