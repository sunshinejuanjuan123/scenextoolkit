# README

基础环境镜像构建。

## 构建镜像

### 基础镜像
```sh
docker build -f docker/Dockerfile.basic -t cuda11.8-python3.9-ubuntu18.04 .
```

### 功能镜像
```sh
docker build -f docker/Dockerfile.sdk -t cuda11.8-python3.9-ubuntu18.04-scenex .
```

## 运行镜像
```sh
docker run --shm-size=4g --runtime=nvidia --rm -it --name cuda118 --network=host --runtime=nvidia -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=compute,video,utility -v /data/workspace:/workspace cuda11.8-python3.9-ubuntu18.04 /bin/bash
```
运行参数详见 `ChatGPT`

## 安装环境
```sh
pip install -r requirements.txt
pip install .
```
