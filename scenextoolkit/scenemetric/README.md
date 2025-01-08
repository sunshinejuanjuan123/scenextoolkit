# README

场景质量评测工具，当前基于 `YOLO` & `TwinLiteNet` 进行开发。

## 环境配置

公司环境下配置torch：
```bash
python -m pip install torch==1.12.0+cu113 #在 sensetime repo下
python -m pip install torchvision==0.13.0+cu113 torchaudio==0.12.0 --extra-index-url https://download.pytorch.org/whl/cu113
```

`TwinLiteNet` 的 环境配置请见仓库根目录 `requirements-TLNN.txt`。

## 使用
修改当前目录下 `main.py` 入口中的 `images_folder` 指定本地路径进行评测，将输出 `metric` 文件夹及结果。

修改当前目录下 `post.py` 入口中的 `images_folder` 指定相机图片文件夹，进行 7V 图像合并和视频输出。