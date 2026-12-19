cmake_minimum_required(VERSION 3.8)
project(hyeopdong_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArbiterStatus.msg"
  "msg/JogCommand.msg"
  "msg/FsmStatus.msg"
  "msg/StationConfig.msg"
  "srv/ManageLease.srv"
  "srv/Estop.srv"
  "srv/Transition.srv"
  "srv/SystemCommand.srv"
  "srv/SyncStatus.srv"
  "srv/SetForceControl.srv"
  "srv/SetGripper.srv"
  "srv/SubmitOrder.srv"
  "srv/BrickDecision.srv"
  "srv/ConfirmPickup.srv"
  "srv/CancelOrder.srv"
  "srv/SaveCalibration.srv"
  "srv/GetOrderSteps.srv"
  "action/ExecuteMotion.action"
  "action/RunOrder.action"
  DEPENDENCIES builtin_interfaces action_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
