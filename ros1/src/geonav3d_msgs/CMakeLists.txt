cmake_minimum_required(VERSION 3.0.2)
project(geonav3d_msgs)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  std_msgs
  geometry_msgs
)

add_service_files(
  FILES
  ApplyMapEdit.srv
  ClearMapEdits.srv
  DeleteNamedData.srv
  ExportNavigationSnapshot.srv
  GetNavigationMapMeta.srv
  ListNamedData.srv
  LoadMapEdits.srv
  LoadNamedData.srv
  LoadNavigationMapPackage.srv
  RedoMapEdit.srv
  SaveMapEdits.srv
  SaveNamedData.srv
  SaveNavigationMapPackage.srv
  UndoMapEdit.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs geometry_msgs
)
