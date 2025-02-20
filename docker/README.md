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
docker run --shm-size=4g --runtime=nvidia --rm -it --name cuda118 --network=host --runtime=nvidia -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=compute,video,utility -v /data/workspace:/workspace cuda11.8-python3.9-ubuntu18.04-scenex /bin/bash
```
运行参数详见 `ChatGPT`

## 功能测试

### 数据下载
```sh
export AWS_ACCESS_KEY_ID=05260C8CACB748E6A359E4440EAFD4F6
export AWS_SECRET_ACCESS_KEY=84B7ED56C44B4570BF2F9AE86530504D
export CASENAME=2024_07_07_12_32_45_3DGS_UE
python -m awscli s3 sync s3://e2e-metric/ue_scene/$CASENAME/ /workspace/$CASENAME/ \
--endpoint-url=http://aoss-business-v2.st-sh-01.sensecoreapi-oss.cn \
--exclude "metric/*"
```

### 2D评测
```sh
scenemetric -i /workspace/$CASENAME/ -r
```
评测结果存储在 `/workspace/$CASENAME/metric`, 应当生成视频 `camera2D-combine.mp4` 等.