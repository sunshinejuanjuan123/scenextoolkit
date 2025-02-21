#!/bin/bash

# 定义 PS4 变量，增加颜色（ANSI 颜色代码）
BLUE='\033[1;34m'  # 红色
NC='\033[0m'      # 重置颜色

export PS4="${BLUE}>>> ${BASH_SOURCE}:${LINENO} ${NC}"  # 显示文件名、行号、函数名
set -x

S3Path=$1 # private_cloud:s3://e2e-metric/ue_scene_test/2024_07_07_13_28_35_3DGS_UE

if [ -z "$S3Path" ]; then
    echo "错误：S3Path 不能为空！请提供有效的 S3 路径。" >&2
    exit 1
fi

docker exec -it scenex /bin/bash -c "bash scripts/docker/run_metric.sh $S3Path"
docker exec -it detr3d /bin/bash -c "cd /root/code/detr3d; bash run_detr3d_with_config.sh $S3Path"
docker exec -it scenex /bin/bash -c "bash scripts/docker/run_report.sh $S3Path"

set +x
