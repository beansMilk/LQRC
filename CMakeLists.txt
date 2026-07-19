cmake_minimum_required(VERSION 3.0.2)
project(cdc_download_pkg)

## 编译选项
add_compile_options(-std=c++17)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE "Debug")

## 寻找 ROS 依赖（添加 message_generation）
find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  message_generation  # 添加这个，用于生成 srv 头文件
)

## 寻找系统库
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)

## 寻找 CSerialPort
find_package(CSerialPort REQUIRED)

## 添加服务文件（关键部分！）
add_service_files(
  FILES
  start_cdc_sub.srv
  stop_cdc_sub.srv
  cmd_queue.srv
)

## 生成消息/服务（即使没有 .msg 也需要调用）
generate_messages(
  DEPENDENCIES
  geometry_msgs
)

## catkin 包配置（添加 message_runtime）
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp geometry_msgs message_runtime  # 添加 message_runtime
)

## 手动添加库路径
link_directories(
  /usr/local/lib
  /usr/lib/x86_64-linux-gnu
)

## 包含头文件目录
include_directories(
  include
  include/${PROJECT_NAME}
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
  ${CSerialPort_INCLUDE_DIRS}
  ${CMAKE_CURRENT_BINARY_DIR}  # 重要！包含生成的头文件路径
)

## 创建核心库（只放 .cpp 文件）
add_library(${PROJECT_NAME}_core
  src/CDC_module.cpp
)

## 添加可执行文件
add_executable(${PROJECT_NAME}_node
  src/cdc_download.cpp
)

## 添加依赖（重要！确保 srv 头文件先生成）
add_dependencies(${PROJECT_NAME}_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
  ${PROJECT_NAME}_generate_messages_cpp
)

add_dependencies(${PROJECT_NAME}_core
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
  ${PROJECT_NAME}_generate_messages_cpp  # 库也需要依赖
)

## 链接库
target_link_libraries(${PROJECT_NAME}_core
  ${catkin_LIBRARIES}
  ${Eigen3_LIBS}
  cserialport
  ${CMAKE_THREAD_LIBS_INIT}
  pthread
  rt
)

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}_core
  ${catkin_LIBRARIES}
  ${Eigen3_LIBS}
  cserialport
  ${CMAKE_THREAD_LIBS_INIT}
  pthread
  rt
)

## 安装
install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

catkin_install_python(PROGRAMS
  scripts/test_cdc_download.py
  scripts/test_upload_and_cmd.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)