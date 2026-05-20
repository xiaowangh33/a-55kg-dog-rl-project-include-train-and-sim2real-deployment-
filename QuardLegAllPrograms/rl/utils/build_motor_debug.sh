#!/bin/bash
# 编译电机调试工具

cd "$(dirname "$0")"

echo "编译电机调试工具..."

# SOEM路径
SOEM_SOURCE_INCLUDE="../../motor/ec_sample_torque/SOEM/SOEM/include"
SOEM_BUILD_INCLUDE="../../motor/ec_sample_torque/build/soem_build/include"
SOEM_OSAL="../../motor/ec_sample_torque/SOEM/SOEM/osal"
SOEM_OSAL_LINUX="../../motor/ec_sample_torque/SOEM/SOEM/osal/linux"
SOEM_OSHW_LINUX="../../motor/ec_sample_torque/SOEM/SOEM/oshw/linux"
SOEM_LIB="../../motor/ec_sample_torque/build/soem_build/libsoem.a"
SOEM_UTILITY="../../motor/ec_sample_torque/soem_utlity.h"

# 检查依赖
if [ ! -f "$SOEM_LIB" ]; then
    echo "错误: 未找到SOEM库: $SOEM_LIB"
    echo "请先编译SOEM库:"
    echo "  cd ../../motor/ec_sample_torque"
    echo "  mkdir -p build && cd build"
    echo "  cmake .."
    echo "  make"
    exit 1
fi

if [ ! -f "$SOEM_UTILITY" ]; then
    echo "错误: 未找到soem_utlity.h: $SOEM_UTILITY"
    exit 1
fi

# 编译
echo "使用以下包含路径："
echo "  - $SOEM_BUILD_INCLUDE"
echo "  - $SOEM_SOURCE_INCLUDE"
echo "  - $SOEM_OSAL"
echo "  - $SOEM_OSAL_LINUX"
echo "  - $SOEM_OSHW_LINUX"
echo ""

g++ -o motor_debug_tool_with_limit motor_debug_tool_with_limit.cpp \
    -I"$SOEM_BUILD_INCLUDE" \
    -I"$SOEM_SOURCE_INCLUDE" \
    -I"$SOEM_OSAL" \
    -I"$SOEM_OSAL_LINUX" \
    -I"$SOEM_OSHW_LINUX" \
    -I../../motor/ec_sample_torque \
    "$SOEM_LIB" \
    -lm -lpthread -std=c++11 -Wall -Wextra \
    2>&1

if [ $? -eq 0 ]; then
    echo "✓ 编译成功！"
    echo ""
    echo "使用方法（需要root权限）："
    echo "  sudo ./motor_debug_tool_with_limit [网络接口]"
    echo "  例如: sudo ./motor_debug_tool_with_limit enp2s0"
else
    echo "✗ 编译失败"
    exit 1
fi
