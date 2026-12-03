#!/bin/sh
# 从本文件的位置找到模型，保持调用者的工作目录，便于找到截图和导出文件。
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd -P)
if [ "$#" -eq 0 ]; then
    set -- "$root/examples/arm/scene.xml"
fi
exec /bin/sh "$root/scripts/mujoco" simulate "$@"
