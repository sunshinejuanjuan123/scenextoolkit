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
本项目为端到端仿真场景库工具箱，旨在提供通用的E2E数据校验、修正、转换等功能。

## 1 主要功能

# Quick Start

## 1 安装方式

```
TODO
```

## 2 快速测试

将delivery的pvb数据转化为uniscenes数据。
-i 为输入文件，-o 为输出目录，-a 为Aoss配置文件，-s为s3目标路径。-d 为启用下载，-c 为启用转换，-u 为启用上传，-m 为多线程模式。

可以使用Logxtoolkit -d 命令来可视化e2e_data.json文件。

```bash
 python -m scenextoolkit.sceneconverter.papgt2uniscene -i "test/pvbjsonl/新腾讯地图_安亭路口 copy.jsonl" -o /data/pvbconverter_all/ -a ../aoss.conf -c -d -u -m -s private_cloud:s3://e2e-metric/unisceneGt/
```

# Tutorial

```
TODO
```

# FAQ