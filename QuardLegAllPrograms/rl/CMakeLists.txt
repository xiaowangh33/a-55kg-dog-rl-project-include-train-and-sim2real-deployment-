cmake_minimum_required(VERSION 3.10)

project(rl_controller)

set(CMAKE_BUILD_TYPE Release)
add_definitions(-w) # warning ignore
add_compile_options(-fPIC)

# ========== 控制选项 ==========
set(BUILD_PLATFORM "x86" CACHE STRING "select build cpu type")
option(BUILD_SIM ON)
option(USE_RAISIM OFF)

set(USE_MJCPP ON)
set(USE_RAISIM OFF)
option(SEND_REMOTE OFF)
# option(USE_ONNX "Use ONNXRuntime" ON)
option(USE_MJCPP "Use Mujoco C++" ON)


#######################################################################################
# Use reusable helper for RoboLibPro linking and defaults.
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
if(NOT DEFINED ROBO_PRO_INSTALL_PATH)
    set(ROBO_PRO_INSTALL_PATH "/usr/local/RoboLibPro" CACHE PATH "RoboLibPro install prefix")
endif()
include("${ROBO_PRO_INSTALL_PATH}/cmake/robo_core_helpers.cmake")
robo_set_defaults()
find_package(Eigen3 REQUIRED)
list(APPEND COMMON_INCLUDE_DIRS 
${EIGEN3_INCLUDE_DIRS}
)

# ========== Pinocchio 刚体动力学（重力补偿） ==========
# 安装在 anaconda3 中，需指定 CMAKE_PREFIX_PATH
if(NOT BUILD_SIM)
  list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/anaconda3")
  find_package(pinocchio REQUIRED)
  message(STATUS "Pinocchio found: ${pinocchio_VERSION}")
endif()
#######################################################################################
# RoboLibPro dependencies include (nlohmann/json)
if (BUILD_PLATFORM STREQUAL "arm")
  set(ROBO_PRO_DEPS_DIR "${ROBO_PRO_INSTALL_PATH}/dependencies_aarch64-linux-gnu")
else()
  set(ROBO_PRO_DEPS_DIR "${ROBO_PRO_INSTALL_PATH}/dependencies_local")
endif()
# 优先使用 RoboLibPro 依赖的第三方头文件（包含 nlohmann/json 3.12.0）
# include_directories(BEFORE ${ROBO_PRO_INSTALL_PATH}/dependencies_${CROSS_COMPILE_TYPE}/include)



if (BUILD_PLATFORM STREQUAL arm)
  message("this is arm platform")
  set(BUILD_SIM OFF)
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++") 
else()
  message("this is x86 platform")
endif()
set(CMAKE_CXX_STANDARD 17)

if (SEND_REMOTE)
  set(BUILD_SIM OFF)
endif()

# ========== 显示参数 ==========
message("BUILD_PLATFORM: ${BUILD_PLATFORM}")
message("BUILD_SIM:      ${BUILD_SIM}")
message("SEND_REMOTE:    ${SEND_REMOTE}")
# message("USE_ONNX:       ${USE_ONNX}")
message("USE_MJCPP:      ${USE_MJCPP}")

# 路径设置
get_filename_component(WORKSPACE_DIR ./ ABSOLUTE)
set(THIRD_PARTY ${WORKSPACE_DIR}/third_party)

# torch setting
# set(Torch_DIR "${THIRD_PARTY}/libtorch/${BUILD_PLATFORM}/share/cmake/Torch")
# find_package(Torch REQUIRED)
# message("Torch_DIR:  ${Torch_DIR}")

# ONNX
set(ONNX_RUNTIME_ROOT "${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}")
message("Using ONNXRuntime from: ${ONNX_RUNTIME_ROOT}")


# ONNX setting
# if (USE_ONNX)
#   add_definitions(-DUSE_ONNX)

#   include_directories(${ONNX_RUNTIME_ROOT}/include)
#   link_directories(${ONNX_RUNTIME_ROOT}/lib)
# endif()
include_directories(${ONNX_RUNTIME_ROOT}/include)
link_directories(${ONNX_RUNTIME_ROOT}/lib)


# MuJoCo（仅仿真模式下启用）
set(MUJOCO_ROOT "${THIRD_PARTY}/mujoco/${BUILD_PLATFORM}")
if (USE_MJCPP AND BUILD_SIM)
  message("USE_MJCPP enabled (simulation), loading MuJoCo headers from ${MUJOCO_ROOT}")
  add_definitions(-DUSE_MJCPP)
  include_directories(${MUJOCO_ROOT}/include)
  link_directories(${MUJOCO_ROOT}/lib)
endif()





# ========== Include 头文件路径 ==========
include_directories(
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/gamepad/include
  ${THIRD_PARTY}/Lite3_MotionSDK/include/common
  ${THIRD_PARTY}/Lite3_MotionSDK/include
  types
  utils
  interface/robot
  interface/user_command
  state_machine
  run_policy
  # ${TORCH_INCLUDE_DIRS}
  ${ONNX_RUNTIME_ROOT}/include
  ${MUJOCO_ROOT}/include
  ${ROBO_PRO_DEPS_DIR}/include
  ${ROBO_PRO_DEPS_DIR}/include/nlohmann
)

# 非仿真模式下才包含硬件相关头文件路径
if(NOT BUILD_SIM)
  include_directories(
    # IMU相关头文件路径
    ../imu/products-master/drivers
    ../imu/products-master/examples/C
    # EtherCAT相关头文件路径
    ../motor/ec_sample_torque
    ../motor/ec_sample_torque/SOEM/SOEM/include
  )
endif()

# ========== 添加 interface 子模块 ==========
add_subdirectory(interface)

# ========== 仿真器宏定义 ==========
if (BUILD_SIM)
  if(USE_RAISIM)
    add_definitions(-DUSE_RAISIM)
    set(raisim_DIR "your path to raisim")
    find_package(raisim CONFIG REQUIRED)
  endif()
endif()

# ========== 设置部署路径 ==========
# 如果涉及到
if (SEND_REMOTE)
  set(PATH_LIB "../lib")
  set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE) 
  set(CMAKE_INSTALL_RPATH "${PATH_LIB}/onnxruntime/${BUILD_PLATFORM}/lib")
  # set(CMAKE_INSTALL_RPATH ${PATH_LIB}/libtorch/${BUILD_PLATFORM}/lib)
endif()

# ========== 收集源文件 ==========
file(GLOB_RECURSE STATE_MACHINE_SRC "state_machine/*.c*")
file(GLOB_RECURSE RUN_POLICY_SRC "run_policy/*.cpp")
file(GLOB_RECURSE SHARE_SRC "share/*.cc")

# IMU源文件（C代码，用于整合接口）- 只在非仿真模式下编译
set(IMU_SOURCES "")
if(NOT BUILD_SIM)
    set(IMU_SOURCES
        ../imu/products-master/drivers/hipnuc_dec.c
        ../imu/products-master/examples/C/serial_port.c
    )
endif()

# EtherCAT SOEM库路径（在rl/目录下）
set(SOEM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/SOEM/SOEM")
set(SHARE_FILES "${CMAKE_CURRENT_SOURCE_DIR}/share")

add_executable(rl_deploy main.cpp ${STATE_MACHINE_SRC} ${RUN_POLICY_SRC} ${IMU_SOURCES} ${SHARE_SRC})

# ========== EtherCAT SOEM库 ==========
# 尝试添加SOEM库（如果存在且非仿真模式）
set(SOEM_LIB "")
if(EXISTS "${SOEM_ROOT}/CMakeLists.txt" AND NOT BUILD_SIM)
    add_subdirectory(${SOEM_ROOT} soem_build EXCLUDE_FROM_ALL)
    set(SOEM_LIB soem)
    message(STATUS "找到SOEM库，将链接到rl_deploy")
elseif(NOT BUILD_SIM)
    message(STATUS "未找到SOEM库，EtherCAT功能可能不可用")
endif()

# ========== 链接基本库 ==========
if(BUILD_SIM)
  target_link_libraries(rl_deploy PRIVATE interface dw -lpthread -lpthread -lm -lrt -ldl -lstdc++ onnxruntime)
else()
  if(SOEM_LIB)
    target_link_libraries(rl_deploy PRIVATE interface ${SOEM_LIB} pinocchio::pinocchio -lpthread -lm -lrt -ldl -lstdc++ onnxruntime)
  else()
    target_link_libraries(rl_deploy PRIVATE interface pinocchio::pinocchio -lpthread -lm -lrt -ldl -lstdc++ onnxruntime)
  endif()
endif()

# if (USE_ONNX)
#   target_link_libraries(rl_deploy onnxruntime)
#   # target_link_libraries(rl_deploy torch)
# endif()

# MuJoCo

if (BUILD_SIM)
  if (USE_MJCPP)
    message("build simulation mujoco")
    target_link_libraries(rl_deploy PRIVATE mujoco glfw)
  endif()
endif()

if (BUILD_SIM)
  link_directories(${THIRD_PARTY}/Lite3_MotionSDK/lib)
  target_link_libraries(rl_deploy PRIVATE
      ${PROJECT_SOURCE_DIR}/third_party/Lite3_MotionSDK/lib/libdeeprobotics_legged_sdk_x86_64.so
      pthread
      rt
  )
else()
  # 非仿真模式：只在ARM平台链接ARM版本的SDK库
  # x86平台使用整合硬件接口，不需要旧SDK库
  if (BUILD_PLATFORM STREQUAL "arm")
    target_link_libraries(rl_deploy PRIVATE
        ${PROJECT_SOURCE_DIR}/third_party/Lite3_MotionSDK/lib/libdeeprobotics_legged_sdk_aarch64.so
        pthread
        rt
    )
  else()
    # x86平台：整合硬件接口不依赖旧SDK库
    target_link_libraries(rl_deploy PRIVATE
        pthread
        rt
    )
  endif()
endif()

if (BUILD_SIM)
    target_compile_definitions(rl_deploy PRIVATE BUILD_SIMULATION)
endif()

# SDK动态链接库
# link_directories(${THIRD_PARTY}/Lite3_MotionSDK/lib)
# target_link_libraries(rl_deploy
#     ${PROJECT_SOURCE_DIR}/third_party/Lite3_MotionSDK/lib/libdeeprobotics_legged_sdk_x86_64.so
#     pthread
#     rt
# )

# for real
# target_link_libraries(rl_deploy
#     ${PROJECT_SOURCE_DIR}/third_party/Lite3_MotionSDK/lib/libdeeprobotics_legged_sdk_aarch64.so
#     pthread
#     rt
# )




# Raisim
if (BUILD_SIM)
  if(USE_RAISIM)
    message("build simulation raisim")
    target_link_libraries(rl_deploy PRIVATE raisim::raisim)
  endif()
endif()


# 连接robolibpro
list(APPEND COMMON_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/src_gen")
list(APPEND COMMON_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/share")

target_include_directories(rl_deploy PRIVATE ${COMMON_INCLUDE_DIRS})
link_robo_core(rl_deploy)

# 真机：URDF 零位复位检查（无 robo_core / 无 ONNX）
if(NOT BUILD_SIM)
  add_executable(urdf_zero_reset urdf_zero_reset_main.cpp ${IMU_SOURCES} ${SHARE_SRC})
  target_include_directories(urdf_zero_reset PRIVATE ${COMMON_INCLUDE_DIRS})
  if(SOEM_LIB)
    target_link_libraries(urdf_zero_reset PRIVATE interface ${SOEM_LIB} pinocchio::pinocchio -lpthread -lm -lrt -ldl -lstdc++)
  else()
    target_link_libraries(urdf_zero_reset PRIVATE interface pinocchio::pinocchio -lpthread -lm -lrt -ldl -lstdc++)
  endif()
  if (BUILD_PLATFORM STREQUAL "arm")
    target_link_libraries(urdf_zero_reset PRIVATE
        ${PROJECT_SOURCE_DIR}/third_party/Lite3_MotionSDK/lib/libdeeprobotics_legged_sdk_aarch64.so
    )
  endif()
  link_robo_core(urdf_zero_reset)
endif()

# set_target_properties(rl_deploy PROPERTIES CXX_STANDARD 17)
# install(TARGETS
#     rl_deploy
# )


if (SEND_REMOTE)
  add_custom_target(push_to_robot ALL DEPENDS rl_deploy)
  add_custom_command(
    TARGET push_to_robot POST_BUILD
    COMMAND ./scripts/sftp_to_remote.sh
    WORKING_DIRECTORY ..
    COMMENT "run sftp_to_remote.sh"
  )
endif()
