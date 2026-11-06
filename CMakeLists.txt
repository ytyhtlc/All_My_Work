cmake_minimum_required(VERSION 3.10)
project(rm_description)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS)
find_package(gazebo REQUIRED)

###################################
## catkin specific configuration ##
###################################
catkin_package(
        CATKIN_DEPENDS
)

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(mecanum_contact SHARED src/mecanum_contact.cpp)
target_link_libraries(mecanum_contact ${GAZEBO_LIBRARIES})
target_compile_features(mecanum_contact PRIVATE cxx_std_17)

#############
## Install ##
#############

# Mark resource files for installation
install(
        DIRECTORY meshes urdf launch
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# Mark other files for installation
install(
        DIRECTORY doc
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(TARGETS mecanum_contact
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
