dirname="$( cd "$( dirname "$0" )" >/dev/null 2>&1 && pwd )" #获取绝对目录
export PROGRAM_ROOT_PATH=$dirname
export ROBO_PRO_INSTALL_PATH="/usr/local/RoboLibPro"
export ROBO_WORKSPACE="quardLeg"
rm /dev/shm/${ROBO_WORKSPACE}*
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:"${ROBO_PRO_INSTALL_PATH}/lib"

# Float mode: MUJOCO_FLOAT_MODE=1 ./run_mj.sh → robot base stays in place, joints movable
if [ "${MUJOCO_FLOAT_MODE}" = "1" ]; then
    echo "MUJOCO_FLOAT_MODE=1: robot base fixed in space (chirp debugging mode)"
fi

${ROBO_PRO_INSTALL_PATH}/bin/robo_core_main "PROGRAM_ROOT_PATH" "/Sources/quardLeg_mj.json"
