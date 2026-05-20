cmake_minimum_required(VERSION 3.22)
project(ec_sample_torque C)

# 设置 C 标准
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING
    "Choose the type of build, options are: None Debug Release RelWithDebInfo MinSizeRel."
    FORCE)
endif()

# 查找 SOEM 库
# 方法1: 尝试通过 add_subdirectory 包含 SOEM（如果 SOEM 在相对路径中）
set(SOEM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../SOEM/SOEM" CACHE PATH "Path to SOEM source directory")

if(EXISTS "${SOEM_ROOT}/CMakeLists.txt")
  message(STATUS "找到 SOEM 源码目录: ${SOEM_ROOT}")
  add_subdirectory(${SOEM_ROOT} soem_build EXCLUDE_FROM_ALL)
  set(SOEM_TARGET soem)
  set(SOEM_FOUND TRUE)
else()
  # 方法2: 尝试 find_package（如果 SOEM 已安装）
  find_package(soem QUIET)
  if(soem_FOUND)
    message(STATUS "找到已安装的 SOEM 库")
    set(SOEM_TARGET soem::soem)
    set(SOEM_FOUND TRUE)
  else()
    message(FATAL_ERROR 
      "未找到 SOEM 库！\n"
      "请确保 SOEM 源码位于: ${SOEM_ROOT}\n"
      "或者通过 -DSOEM_ROOT=<path> 指定 SOEM 源码路径\n"
      "或者先安装 SOEM 库")
  endif()
endif()

# 创建可执行文件
add_executable(ec_sample_sea_true ec_sample_sea_true.c)

# 设置包含目录（用于找到 soem_utlity.h）
target_include_directories(ec_sample_sea_true PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}
)

# 链接库
target_link_libraries(ec_sample_sea_true
  ${SOEM_TARGET}
  m          # 数学库
  pthread    # POSIX 线程库
)

# 编译选项
target_compile_options(ec_sample_sea_true PRIVATE
  -Wall
  -Wextra
)

# 安装配置
install(TARGETS ec_sample_sea_true DESTINATION bin)
