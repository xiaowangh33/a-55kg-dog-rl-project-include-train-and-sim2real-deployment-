#!/usr/bin/env bash
#get_robo_pro_install_dir.sh
dirname="$( cd "$( dirname "$0" )" >/dev/null 2>&1 && pwd )"

if [ -d "$dirname/RoboLibPro" ]; then
    echo "$dirname/RoboLibPro"
else
    echo "/usr/local/RoboLibPro"
fi