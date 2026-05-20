#!/usr/bin/env bash
# 永远不要更新此文件!!!!!!!!!runUpdate.sh
set -euo pipefail
dirname="$( cd "$( dirname "$0" )" >/dev/null 2>&1 && pwd )" #获取绝对目录
cp ${dirname}/_runUpdate.sh ${dirname}/_runUpdate_tmp.sh
if bash "${dirname}/_runUpdate_tmp.sh" "$@"; then
	rc=0
else
	rc=$?
fi
rm -f "${dirname}/_runUpdate_tmp.sh"
exit ${rc}