cmake_minimum_required(VERSION 3.22)
project(soem_ros2_node LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(SOEM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/third_party/SOEM)

set(SOEM_CORE_SOURCES
  ${SOEM_ROOT}/src/ec_base.c
  ${SOEM_ROOT}/src/ec_coe.c
  ${SOEM_ROOT}/src/ec_config.c
  ${SOEM_ROOT}/src/ec_dc.c
  ${SOEM_ROOT}/src/ec_eoe.c
  ${SOEM_ROOT}/src/ec_foe.c
  ${SOEM_ROOT}/src/ec_main.c
  ${SOEM_ROOT}/src/ec_print.c
  ${SOEM_ROOT}/src/ec_soe.c
  ${SOEM_ROOT}/osal/linux/osal.c
  ${SOEM_ROOT}/oshw/linux/oshw.c
  ${SOEM_ROOT}/oshw/linux/nicdrv.c
)

add_library(soem_vendor STATIC ${SOEM_CORE_SOURCES})
target_include_directories(soem_vendor PUBLIC
  ${SOEM_ROOT}/include
  ${SOEM_ROOT}/osal
  ${SOEM_ROOT}/osal/linux
  ${SOEM_ROOT}/oshw/linux
  ${SOEM_ROOT}/src
)
target_link_libraries(soem_vendor PUBLIC pthread rt)

add_executable(soem_motor_node src/soem_motor_node.cpp)
target_include_directories(soem_motor_node PRIVATE
  ${SOEM_ROOT}/include
)
target_link_libraries(soem_motor_node
  soem_vendor
)
ament_target_dependencies(soem_motor_node
  rclcpp
  std_msgs
  std_srvs
)

install(TARGETS soem_motor_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()

