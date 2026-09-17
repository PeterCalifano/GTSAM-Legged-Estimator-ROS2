cmake_minimum_required(VERSION 3.16)
project(hyper2_legged_estimator_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FeatureObservation.msg"
  "msg/FeatureFrame.msg"
  "msg/GraphHealth.msg"
  "msg/VisualHealth.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime std_msgs)
ament_package()
