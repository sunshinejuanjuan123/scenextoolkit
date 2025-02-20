#!/bin/bash

PIP_PATH="${1:-$(which pip3)}"

# 安装 `AOSS` 依赖：
cd "$(dirname "$0")/../deps" && pwd && mkdir -p tmp
# wget https://quark.aoss.cn-sh-01.sensecoreapi-oss.cn/quarkoss/release/sdk/aoss-python-sdk-2.2.6.tar.gz
tar -zxvf aoss-python-sdk-2.2.6.tar.gz -C tmp
cd tmp/aoss-python-sdk-2.2.6
$PIP_PATH install .
