
cmake_minimum_required(VERSION 3.10)
project(hero_chassis_controller)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## usr var
set(HERO_PKG
        roscpp
        roslint
        controller_interface
        hardware_interface
        geometry_msgs
        pluginlib
        control_toolbox
        sensor_msgs
        std_msgs
        nav_msgs
        tf2
        tf2_ros
        tf2_geometry_msgs
        dynamic_reconfigure)


## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

find_package(catkin REQUIRED
        COMPONENTS
        ${HERO_PKG}
)

find_package(X11 REQUIRED)

generate_dynamic_reconfigure_options(
        cfg/HeroChassis.cfg
)

##hand make code shuang!

###################################
## catkin specific configuration ##
###################################
catkin_package(
        INCLUDE_DIRS include
        LIBRARIES
        CATKIN_DEPENDS ${HERO_PKG}
        DEPENDS
)

###########
## Build ##
###########

include_directories(
        include
        ${catkin_INCLUDE_DIRS}
        ${X11_INCLUDE_DIR}
)

add_library(
        ${PROJECT_NAME}
        SHARED
        src/${PROJECT_NAME}.cpp
        src/single_joint_position_controller.cpp
)

add_dependencies(
        ${PROJECT_NAME}
        ${catkin_EXPORTED_TARGETS}
        ${PROJECT_NAME}_gencfg
)

target_link_libraries(
        ${PROJECT_NAME}
        ${catkin_LIBRARIES}
)

add_executable(
        wasd_teleop
        src/wasd_teleop.cpp
)
add_dependencies(
        wasd_teleop
        ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(
        wasd_teleop
        ${catkin_LIBRARIES}
        ${X11_LIBRARIES}
)


roslint_cpp()
