cmake_minimum_required(VERSION 3.16)
project(warehouse_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Location.msg"
  "msg/CellState.msg"
  "msg/RackState.msg"
  "msg/StackerState.msg"
  "msg/IoState.msg"
  "msg/AmrState.msg"
  "msg/Order.msg"
  "msg/OrderList.msg"
  "srv/SetIo.srv"
  "srv/FindCell.srv"
  "srv/SetDeck.srv"
  "srv/SubmitOrder.srv"
  "action/TransferBox.action"
  "action/AmrGo.action"
  DEPENDENCIES std_msgs builtin_interfaces action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
