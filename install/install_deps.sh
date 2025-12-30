#!/bin/bash

PIP_PATH="${1:-$(which pip3)}"

cd "$(dirname "$0")/.."
pwd

$PIP_PATH install -r requirements.txt
# $PIP_PATH install ultralytics