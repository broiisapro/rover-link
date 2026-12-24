cmake_minimum_required(VERSION 3.8)
project(rover_link_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TeleopCommand.msg"
  "msg/Heartbeat.msg"
  "msg/EStop.msg"
  "msg/RoverState.msg"
  "msg/ScienceSample.msg"
  "msg/VideoFrame.msg"
  "msg/VideoStats.msg"
  "msg/ReceiverReport.msg"
  "msg/BitrateCommand.msg"
  "msg/KeyframeRequest.msg"
  "msg/LinkProbe.msg"
  "msg/LinkQuality.msg"
  "msg/BudgetAllocation.msg"
  "msg/VideoShard.msg"
  "msg/RadioHealth.msg"
  "msg/VideoMode.msg"
  "msg/ResumeTeleop.msg"
  "msg/LinkMode.msg"
  "msg/Breadcrumb.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
