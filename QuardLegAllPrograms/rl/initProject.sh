 #!/bin/bash
dirname="$( cd "$( dirname "$0" )" >/dev/null 2>&1 && pwd )" #获取绝对目录
DIR="$(cd "$(dirname "$0")" && pwd)"
export robolibpro_version=$(head -n 1 "${DIR}/RoboLibProVersion")

export PROGRAM_ROOT_PATH=$dirname
export ROBO_PRO_INSTALL_PATH=$dirname/../../RoboLibProInstall_$robolibpro_version #RoboProInstall在的上级目录
python3 $ROBO_PRO_INSTALL_PATH/python_scripts/gen_shm_types.py $PROGRAM_ROOT_PATH/Sources/quardLeg.json $PROGRAM_ROOT_PATH/src_gen
#python3 $ROBO_PRO_INSTALL_PATH/python_scripts/gen_web_var.py $PROGRAM_ROOT_PATH/Sources/SOEM_data_shm.yaml $PROGRAM_ROOT_PATH/Sources
cp $ROBO_PRO_INSTALL_PATH/shell_cmds/run_tools $PROGRAM_ROOT_PATH/ -rf