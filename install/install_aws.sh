#!/bin/bash

PYTHON_PATH="${1:-$(which python)}"

# 安装 `AWSCLI` 依赖：
cd "$(dirname "$0")/../deps" && pwd && mkdir -p tmp
# wget https://quark.aoss.cn-sh-01.sensecoreapi-oss.cn/quarkoss/release/awscli-1.25.97.tar.gz
tar -xvf awscli-1.25.97.tar.gz -C tmp
cd tmp/awscli-1.25.97
$PYTHON_PATH setup.py install --user
