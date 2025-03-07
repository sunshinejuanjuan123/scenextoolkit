<div align="center">
    <img src="./doc/header.png" width=10%>
    <h4>自动驾驶端到端仿真场景库工具集</h4>
    <img src="https://img.shields.io/static/v1?label=version&message=1.0.0&color=green">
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
    * [2.1 SceneViewer](#21-sceneviewer)
        * [PAP::pvbGt::PnC](#pappvbgtpnc)
        * [PAP::pvbGt::Camera](#pappvbgtcamera)
        * [PAP::pvbGt::Lidar](#pappvbgtlidar)
        * [UniScene-OpenX](#uniscene-openx)
    * [2.2 SceneConverter](#22-sceneconverter)
        * [PapGt2Uniscene](#papgt2uniscene)
        * [Uniscenes2Detr3D](#uniscenes2detr3d)
        * [PvbGt2UniAD](#pvbgt2uniad)
    * [2.3 SceneMetric](#23-scenemetric)
        * [All in one](#all-in-one)
        * [2D Metric](#2d-metric)
        * [3D Metric](#3d-metric)
        * [3DGS-TensorBoard](#3dgs-tensorboard)
        * [FID](#fid)
        * [Report](#report)

* [FAQ](#faq)


# SceneXToolkit


本项目为端到端仿真场景库工具箱，旨在提供通用的 E2E 数据校验、修正、转换、传输、可视化、评测等功能。

项目的基础协议 `UniScnene` 数据格式及目录结构可参考[ONES](https://ones.ainewera.com/wiki/#/team/Ttz6FJha/space/6rBBpiuE/page/NgYMmLed)。

> Author:
>
> lihan1@senseauto.com
> 
> zhangjiahao1@senseauto.com
> 

## 1 主要功能

* **SceneViewer**: 端到端数据可视化模块，提供 `UniScene`, `pvbGt`, `nuscenes` 等数据集的规控数据、摄像头数据、雷达数据等的动静态可视化。
* **SceneConverter**: 端到端数据协议转换模块，以 `UniScene` 为中心提供多种数据协议的转换。
* **SceneMetric**: 端到端数据质量评测模块，提供 `2D`, `3D` 等维度的数据质量评测。
* **SceneQuery**: 端到端数据质量解析模块，提供统一的解析、查询、转换接口。
* **ScenarioConverter**: `simOpenx::OpenScenario` 协议转换模块，后续拆分。
* **LogcaseChecker**: `simOpenx` Case 合法性检查模块，后续拆分。

# Quick Start

## 1 安装方式

```sh
bash install/install_deps.sh
bash install/install_sdk.sh
```

安装 `AOSS` 依赖：
```sh
bash install/install_aoss.sh
```

安装 `AWSCLI` 依赖：
```sh
bash install/install_aws.sh
```

## 2 快速测试

# Tutorial

```sh
# TODO
pytest
```


### 2.1 SceneViewer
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

#### UniScene-OpenX
```bash
 python -m scenextoolkit.sceneviewer.openx_viewer
```

<img src="./doc/sceneviewer/openx.png" width=75%>


## 2.2 SceneConverter
### PapGt2Uniscene

<span style="color:red;">[DONE]</span> 将delivery的pvb数据转化为uniscenes数据。
-i 为输入文件，-o 为输出目录，-a 为Aoss配置文件，-s为s3目标路径。-d 为启用下载，-c 为启用转换，-u 为启用上传，-m 为多线程模式。其中转换、上传可单独使用，作用于目标路径。
-p 为指定业务线，默认为papgt，papgt_zhiji为智己业务线。

NOTE:
```bash
# 如在使用了自建图区域数据，需要执行：
sudo senseauto-pkm map_sync
```

可以使用Logxtoolkit -d 命令来可视化uniscene_proto.json文件。

```bash
python -m scenextoolkit.sceneconverter.papgt2uniscene --input "test/data/2024-12-25-08-31-30_pilotGtParser.json" --output /data/zhiji/ --convert --download --productline zhiji_papgt
```

必要时:
* 通过 `--multi-thread, -m` 开启多进程。
* 通过 `--aoss-config, -a scenextoolkit/config/aoss.conf` 指定 `AOSS` 配置文件。
* 通过 `--upload, -u` 和 `--s3-path private_cloud:s3://e2e-metric/[path]/` 将转换数据上传 `AOSS`.

### Nuscenes2Uniscene
<span style="color:green;">[TBD]</span> 开源数据接入

### Uniscenes2Detr3D
<span style="color:red;">[DONE]</span> 车端评测数据
具体使用方法可参考[SceneMetric-3d Metric](#3d-metric)部分。

### PvbGt2UniAD
<span style="color:red;">[DONE]</span>

### Uniscenes2UniAD
<span style="color:blue;">[TBD]</span> 车端评测数据

### UniAD2UniScene
<span style="color:blue;">[TBD]</span>

### VD2UniScene
<span style="color:blue;">[TBD]</span>


### 2.3 SceneMetric
使用2d及3d检测算法对uniscene格式的数据进行推理，并计算相应指标。

#### All in One

使用说明：-u，目标uniscene位置，-s 开始uniscene帧数，-e结束uniscene帧数（如果需要取最后一个则不要使用该参数，-1传参结果为取到倒数第二个），--ue是否是ue来源的unisceneproto
```bash
python demo/scripts/metric/one_step_metric.py -u /data/pvbconverter_ue/batch/GtParser_1_22_A02-548 -s 0 {-e -100} {--ue} 
```

#### 2D Metric
使用YOLOv11检测2D bbox，使用TLNN检测车道线及可行驶区域，输出为csv文件及视频。
```bash
python -m scenextoolkit.scenemetric -i {scene_root} -r
```

#### 3D Metric
使用车端Detr3d检测3D bbox，输出为csv文件及视频。

```bash
# 转换并上传评测数据
python -m scenextoolkit.scenemetric -i {scene_root} -d -m -s private_cloud:s3://e2e-metric/unisceneGt/ue12_20 -u
```

提交任务使用 `scenextoolkit/demo/scripts/metric/server.http`, 以下已弃用。


```bash
# 提交评测任务
ssh spetr-docker bash -c '; cd /root/code/detr3d; source /usr/local/lib/miniconda3/bin/activate spider; sh run.sh projects/configs/infer_configs/infer_test.py'

# 取回评测结果
scp -r spetr-docker:/root/code/detr3d/work_dirs/infer_configs/infer_test/cnop_7v/ouput_results {scene_root}/metric
```

#### 3DGS-TensorBoard
解析3dgs的tensorboard日志文件，输出为csv文件。
```bash
# 需替换脚本中的tensorboard日志文件路径
python -m scenextoolkit.scenemetric.tensorboard_parser
```

#### FID
计算原场景及生成重建场景之间的FID相似度，输出为csv文件。

```bash
# 需替换脚本中进行对比的src、dst场景目录
python -m scenextoolkit.scenemetric.fidscore
```

#### Report
将各子任务指标汇总为报告，输出为csv文件。

```bash
# 需替换脚本中的场景目录
python -m scenextoolkit.scenemetric.report
```

# FAQ

## 环境配置

### Q: `torch` 等是否依赖特定版本？
- 暂无特殊依赖，根据系统实际环境安装。

### Q: SceneX GUI 不显示图片？
- 尝试降级 `pillow` 10.x -> 9.x，如 `pip install pillow==9.5.0`。

### Q: RuntimeWarning: networkx backend defined more than once: nx-loopback
- 尝试降级 `networkx` 3.x -> 2.x，如 `pip install "networkx<3.0"`。

### Q: `botocore` 相关属性错误？
- 尝试更新，如 `pip3 install botocore==1.33.13 boto3==1.33.13`

### Q: `MapX`/`LogX` 相关属性错误？
- 通常为安装 MIL 时安装了低版本 `mapxtoolkit`，尝试更新 `pip3 install mapxtoolkit --no-deps -U -i https://repo.sensetime.com/repository/pypi/simple/`。