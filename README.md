<div align="center">
    <img src="./doc/header.png" width=10%>
    <h4>自动驾驶端到端仿真场景库工具集</h4>
    <img src="https://img.shields.io/static/v1?label=version&message=0.1.0&color=green">
    <h3>
        <a href="#quick-start">快速开始</a>
        <span> | </span>
        <a href="#tutorial">使用教程</a>
        <span> | </span>
        <a href="#faq">常见问题</a>
    </h3>
</div>


Table of Contents
=================
* [SceneXToolkit](#scenextoolkit)
    * [1 主要功能](#1-主要功能)
* [Quick Start](#quick-start)
    * [1 安装方式](#1-安装方式)
    * [2 快速测试](#2-快速测试)
* [Tutorial](#tutorial)

* [FAQ](#faq)


# SceneXToolkit

## 1 主要功能

本项目为端到端仿真场景库工具箱，旨在提供通用的E2E数据校验、修正、转换等功能。

# Quick Start

## 1 安装方式

```
pip3 install . --no-deps --ignore-installed --force-reinstall
```

安装依赖：
```bash
wget https://quark.aoss.cn-sh-01.sensecoreapi-oss.cn/quarkoss/release/sdk/aoss-python-sdk-2.2.6.tar.gz
tar -zxvf aoss-python-sdk-2.2.6.tar.gz
cd aoss-python-sdk-2.2.6
pip3 install .

python -m pip install mapxtoolkit logxtoolkit xdataproto xdatalabel -i https://repo.sensetime.com/repository/pypi/simple/

# dirty
python -m pip install easydict

git clone https://gitlab.senseauto.com/flow/logxminingsdk 
cd logxminingsdk
pip3 install .

# 需对 numpy 降级

```

## 2 快速测试

# Tutorial

```sh
# TODO
pytest
```

## 2.1 SceneConverter
### PapGt2Uniscene

<span style="color:red;">[DONE]</span> 将delivery的pvb数据转化为uniscenes数据。
-i 为输入文件，-o 为输出目录，-a 为Aoss配置文件，-s为s3目标路径。-d 为启用下载，-c 为启用转换，-u 为启用上传，-m 为多线程模式。

NOTE:
```bash
# 如在使用了自建图区域数据，需要执行：
sudo senseauto-pkm map_sync
```

可以使用Logxtoolkit -d 命令来可视化e2e_data.json文件。

```bash
 python -m scenextoolkit.sceneconverter.papgt2uniscene -i "test/pvbjsonl/新腾讯地图_安亭路口 copy.jsonl" -o /data/pvbconverter_all/ -a ../aoss.conf -c -d -u -m -s private_cloud:s3://e2e-metric/unisceneGt/
```

### Nuscenes2Uniscene
<span style="color:green;">[TBD]</span> 开源数据接入

### Uniscenes2Detr3D
<span style="color:red;">[DONE]</span> 车端评测数据

### PapGt2UniAD
<span style="color:red;">[DONE]</span>

### Uniscenes2UniAD
<span style="color:blue;">[TBD]</span> 车端评测数据

### UniAD2UniScene
<span style="color:blue;">[TBD]</span>

### VD2UniScene
<span style="color:blue;">[TBD]</span>



### 2.2 SceneViewer
使用可视化工具查看数据状态，支持对papgt原始数据和openx数据进行可视化，路径均指定到数据根目录。

#### PAP::pvbGt::PnC
```bash
 python -m scenextoolkit.viewer.scene_viewer '/data/pvbconverter_all/2024_09_09_13_05_01_pilotGtParser'
```
<img src="./doc/sceneviewer/pvbgtpnc.png" width=75%>

#### PAP::pvbGt::Camera
```bash
 python -m scenextoolkit.viewer.bbox_viewer
```
<img src="./doc/sceneviewer/pvbgtcamera.png" width=75%>

#### PAP::pvbGt::Lidar
```bash
 python -m scenextoolkit.viewer.lidar_viewer
```

<img src="./doc/sceneviewer/pvbgtlidar.png" width=75%>

#### UniScene
```bash
 python -m scenextoolkit.sceneviewer.openx_viewer
```

<img src="./doc/sceneviewer/openx.png" width=75%>




# FAQ


```
TODO
```