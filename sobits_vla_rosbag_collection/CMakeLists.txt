cmake_minimum_required(VERSION 3.28)
project(sobits_vla_rosbag_collection)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sobits_interfaces REQUIRED)
find_package(simulation_interfaces REQUIRED)

find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rosbag2_transport REQUIRED)
find_package(sobits_vla_common REQUIRED)
find_package(sobits_robot_descriptor REQUIRED)


# Find libraries
include_directories(include)

# Library
add_library(${PROJECT_NAME} SHARED
  src/robot_descriptor_loader.cpp
  src/recording_monitor.cpp
  src/bag_metadata_manager.cpp
  src/image_header_size.cpp
  src/topic_builder.cpp
  src/episode_lifecycle.cpp
  src/record_status.cpp
  src/rosbag_collection_params.cpp
  src/rosbag_collection_status.cpp
  src/rosbag_collection.cpp
)

# Link libraries
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sobits_vla::RosbagCollection"
  EXECUTABLE rosbag_collection_node
)

ament_target_dependencies(${PROJECT_NAME}
  "rclcpp"
  "rclcpp_components"
  "rosbag2_cpp"
  "rosbag2_storage"
  "sensor_msgs"
  "rcl_interfaces"
  "sobits_interfaces"
  "simulation_interfaces"
  "yaml_cpp_vendor"
  "rosbag2_transport"
  "sobits_vla_common"
)

# yaml-cpp is found above and its headers are included directly; link it
# explicitly rather than relying on yaml_cpp_vendor to propagate it.
target_link_libraries(${PROJECT_NAME} yaml-cpp sobits_robot_descriptor::sobits_robot_descriptor)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES rosbags/.gitignore
  DESTINATION share/${PROJECT_NAME}/rosbags
)

# Headers are internal to this package: no downstream package includes them,
# so they are deliberately not installed or exported.

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_episode_lifecycle test/test_episode_lifecycle.cpp
    src/episode_lifecycle.cpp)
  target_include_directories(test_episode_lifecycle PRIVATE include)
  ament_target_dependencies(test_episode_lifecycle rosbag2_cpp rosbag2_storage)

  ament_add_gtest(test_record_status test/test_record_status.cpp
    src/record_status.cpp)
  target_include_directories(test_record_status PRIVATE include)

  ament_add_gtest(test_topic_builder test/test_topic_builder.cpp
    src/topic_builder.cpp)
  target_include_directories(test_topic_builder PRIVATE include)
  ament_target_dependencies(test_topic_builder
    rclcpp sensor_msgs rcl_interfaces sobits_interfaces simulation_interfaces
    rosbag2_storage rosbag2_transport)

  ament_add_gtest(test_bag_metadata_manager test/test_bag_metadata_manager.cpp
    src/bag_metadata_manager.cpp src/image_header_size.cpp)
  target_include_directories(test_bag_metadata_manager PRIVATE include)
  ament_target_dependencies(test_bag_metadata_manager
    rclcpp sensor_msgs rcl_interfaces sobits_interfaces simulation_interfaces
    rosbag2_storage rosbag2_transport)
  target_link_libraries(test_bag_metadata_manager yaml-cpp)

  ament_add_gtest(test_robot_descriptor_loader test/test_robot_descriptor_loader.cpp
    src/robot_descriptor_loader.cpp)
  target_include_directories(test_robot_descriptor_loader PRIVATE include)
  ament_target_dependencies(test_robot_descriptor_loader
    rclcpp sensor_msgs rcl_interfaces sobits_interfaces simulation_interfaces
    rosbag2_storage rosbag2_transport)
  target_link_libraries(test_robot_descriptor_loader
    yaml-cpp sobits_robot_descriptor::sobits_robot_descriptor)
endif()

ament_package()
