#!/bin/bash

# EtherCAT 电机力矩控制调试工具编译脚本
# 使用方法: ./build_torque_debug.sh

echo "========== 编译 EtherCAT 电机力矩控制调试工具 =========="

# 设置编译参数
CXX=g++
CXXFLAGS="-std=c++11 -Wall -Wextra -O2 -pthread"
LDFLAGS="-lm -lpthread"

# SOEM 路径和预编译库
SOEM_BUILD_PATH="../../motor/ec_sample_torque/build/soem_build"
SOEM_LIB="$SOEM_BUILD_PATH/libsoem.a"
SOEM_BUILD_INCLUDE="$SOEM_BUILD_PATH/include"
SOEM_SRC_INCLUDE="../../motor/ec_sample_torque/SOEM/SOEM/include"
SOEM_OSAL="../../motor/ec_sample_torque/SOEM/SOEM/osal"
SOEM_OSAL_LINUX="../../motor/ec_sample_torque/SOEM/SOEM/osal/linux"
SOEM_OSHW_LINUX="../../motor/ec_sample_torque/SOEM/SOEM/oshw/linux"

# 检查预编译库是否存在
if [ ! -f "$SOEM_LIB" ]; then
    echo "错误: SOEM 库文件不存在: $SOEM_LIB"
    echo "请先编译 ec_sample_torque 项目: cd ../../motor/ec_sample_torque && mkdir -p build && cd build && cmake .. && make"
    exit 1
fi

# 检查头文件是否存在
if [ ! -d "$SOEM_SRC_INCLUDE" ]; then
    echo "错误: SOEM 源头文件目录不存在: $SOEM_SRC_INCLUDE"
    exit 1
fi

# 编译主程序
echo "编译主程序..."
echo "使用包含路径:"
echo "  - $SOEM_BUILD_INCLUDE"
echo "  - $SOEM_SRC_INCLUDE"
echo "  - $SOEM_OSAL"
echo "  - $SOEM_OSAL_LINUX"
echo "  - $SOEM_OSHW_LINUX"
echo ""

$CXX $CXXFLAGS \
    -I"$SOEM_BUILD_INCLUDE" \
    -I"$SOEM_SRC_INCLUDE" \
    -I"$SOEM_OSAL" \
    -I"$SOEM_OSAL_LINUX" \
    -I"$SOEM_OSHW_LINUX" \
    -I"../../motor/ec_sample_torque" \
    -c torque_debug_tool.cpp -o torque_debug_tool.o

if [ $? -ne 0 ]; then
    echo "错误: 编译主程序失败"
    exit 1
fi

# 链接程序
echo "链接程序..."
$CXX torque_debug_tool.o "$SOEM_LIB" $LDFLAGS -o torque_debug_tool

if [ $? -eq 0 ]; then
    echo "✓ 编译成功!"
    echo ""
    echo "生成的可执行文件: torque_debug_tool"
    echo ""
    echo "使用方法:"
    echo "  sudo ./torque_debug_tool [网络接口]"
    echo "  例如: sudo ./torque_debug_tool enp2s0"
    echo ""
    echo "输入 'help' 查看可用命令"
    echo ""
    echo "主要调试功能:"
    echo "  1. direction <id> <torque> - 测试电机旋转方向和力矩正负关系"
    echo "  2. limit <id> - 测试限位逻辑是否生效（到限位力矩归0）"
    echo "  3. torque <id> <value> - 手动设置电机力矩"
    echo "  4. status - 查看所有电机状态"
else
    echo "错误: 链接失败"
    exit 1
fi

# 清理中间文件
echo "清理中间文件..."
rm -f torque_debug_tool.o

echo "✓ 清理完成"