cmake_minimum_required(VERSION 3.16)
project(datacenter_server_control)
find_package(ament_cmake REQUIRED)
find_package(datacenter_fault_interfaces REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/CheckPressClearance.srv"
  "srv/HddDashboardCommand.srv"
  "srv/InspectionTarget.srv"
  DEPENDENCIES geometry_msgs)
add_library(hdd_bay SHARED src/bay.cpp)
target_compile_features(hdd_bay PRIVATE cxx_std_17)
target_include_directories(hdd_bay PRIVATE ${GAZEBO_INCLUDE_DIRS})
rosidl_get_typesupport_target(press_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(hdd_bay ${GAZEBO_LIBRARIES} gazebo_ode "${press_typesupport}")
ament_target_dependencies(hdd_bay gazebo_ros geometry_msgs rclcpp sensor_msgs std_msgs std_srvs)
install(TARGETS hdd_bay DESTINATION lib)

add_library(fault_indicators SHARED src/fault_indicators.cpp)
target_compile_features(fault_indicators PRIVATE cxx_std_17)
target_include_directories(fault_indicators PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(fault_indicators ${GAZEBO_LIBRARIES})
ament_target_dependencies(fault_indicators datacenter_fault_interfaces gazebo_ros rclcpp std_msgs)
install(TARGETS fault_indicators DESTINATION lib)

ament_environment_hooks("${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
ament_package()
