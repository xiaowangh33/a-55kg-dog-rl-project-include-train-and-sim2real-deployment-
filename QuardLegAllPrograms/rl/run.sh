dirname="$( cd "$( dirname "$0" )" >/dev/null 2>&1 && pwd )" #获取绝对目录
export PROGRAM_ROOT_PATH=$dirname
export ROBO_PRO_INSTALL_PATH="/usr/local/RoboLibPro"
export ROBO_WORKSPACE="quardLeg"
rm /dev/shm/${ROBO_WORKSPACE}*
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:"${ROBO_PRO_INSTALL_PATH}/lib"
${ROBO_PRO_INSTALL_PATH}/bin/robo_core_main "PROGRAM_ROOT_PATH" "/Sources/quardLeg_mj.json"