cmake_minimum_required(VERSION 3.10)
project(px4_offboard_controller)

find_package(catkin REQUIRED COMPONENTS geometry_msgs nav_msgs quadrotor_msgs roscpp std_msgs)
find_package(Eigen3 REQUIRED)
find_package(mavlink REQUIRED)
find_package(Threads REQUIRED)

catkin_package()

add_executable(PX4_Offboard_Controller src/offboard_control.cpp)
target_compile_features(PX4_Offboard_Controller PRIVATE cxx_std_14)
target_include_directories(PX4_Offboard_Controller SYSTEM PRIVATE
  ${catkin_INCLUDE_DIRS} ${mavlink_INCLUDE_DIRS})
target_link_libraries(PX4_Offboard_Controller PRIVATE
  ${catkin_LIBRARIES} Eigen3::Eigen Threads::Threads)
add_dependencies(PX4_Offboard_Controller ${catkin_EXPORTED_TARGETS})

install(TARGETS PX4_Offboard_Controller
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
