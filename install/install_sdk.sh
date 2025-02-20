#!/bin/bash

cd "$(dirname "$0")/.."
pwd

pip3 install -r requirements.txt
pip3 install . --no-deps -U