cmake_minimum_required(VERSION 3.8)
project(hero)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(std_msgs REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io registration filters)

# PCD Relocalization Node
add_executable(pcd_relocalization_node src/pcd_relocalization_node.cpp)
target_include_directories(pcd_relocalization_node PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(pcd_relocalization_node
  ${PCL_LIBRARIES}
)
ament_target_dependencies(pcd_relocalization_node
  rclcpp sensor_msgs nav_msgs geometry_msgs
  tf2 tf2_ros tf2_geometry_msgs pcl_conversions
)

install(TARGETS
  pcd_relocalization_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config urdf meshes rviz map maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/crevis_io.py
  scripts/crevis_io_test.py
  scripts/arm_startup.py
  scripts/arm_io_node.py
  scripts/vision_robot_bridge.py
  scripts/equipment_tcp_server.py
  scripts/pcd_to_2dmap.py
  scripts/glim_to_pcd.py
  scripts/glim_dump_to_pcd.py
  scripts/install_glim.sh
  scripts/install_glim_from_source.sh
  scripts/setup_glim_config.sh
  scripts/scripts/front_obstacle_stop.py
  scripts/scripts/navi.py
  scripts/scripts/apriltag_detect_v7_amr.py
  scripts/scripts/localization_recovery.py
  scripts/scripts/lost_data_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
