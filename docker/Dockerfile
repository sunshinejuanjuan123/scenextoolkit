# 使用 NVIDIA 提供的 CUDA 11.8 基础镜像（Ubuntu 18.04）
FROM nvidia/cuda:11.8.0-base-ubuntu18.04

# 设置环境变量，确保正确加载 NVIDIA 环境
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    PATH="/opt/conda/bin:$PATH"

# change apt source
RUN sed -i "s/security.ubuntu.com/repo.sensetime.com\/repository/g" /etc/apt/sources.list \
&& sed -i "s/archive.ubuntu.com/repo.sensetime.com\/repository/g" /etc/apt/sources.list
RUN sed -Ei 's/^# deb-src /deb-src /' /etc/apt/sources.list

# 安装必要的软件包
RUN apt update && apt install -y --no-install-recommends \
    wget \
    git \
    curl \
    vim \
    ca-certificates \
    build-essential \
    libssl-dev \
    && rm -rf /var/lib/apt/lists/*

RUN apt update && apt install -y --no-install-recommends \
    ffmpeg \
    && rm -rf /var/lib/apt/lists/*

# 安装 Miniconda（Python 3.9）
RUN wget --quiet https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh \
    && bash Miniconda3-latest-Linux-x86_64.sh -b -p /opt/conda \
    && rm Miniconda3-latest-Linux-x86_64.sh \
    && conda clean -afy

# 创建 Python 3.9 环境并激活
RUN conda create -n py39 python=3.9 -y \
    && conda clean -afy

# 设置默认环境为 Python 3.9
ENV CONDA_DEFAULT_ENV=py39

# 确保容器中默认激活 Python 3.9 环境
RUN echo "source activate py39" > ~/.bashrc

# 安装指定的 Python 库及版本
RUN /opt/conda/envs/py39/bin/pip config \
    set global.index-url https://repo.sensetime.com/repository/pypi/simple

RUN /opt/conda/envs/py39/bin/pip install \
    numpy==1.24.3 \
    scipy==1.10.1 \
    opencv-python==4.7.0.72 \
    && rm -rf ~/.cache/pip

RUN /opt/conda/envs/py39/bin/pip install \
    torch \
    torchtext \
    torchvision \
    --index-url https://download.pytorch.org/whl/cu118 \
    && rm -rf ~/.cache/pip

# 确保容器支持 NVIDIA GPU
RUN apt update && apt install -y --no-install-recommends \
    libgl1-mesa-glx \
    libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# 确保镜像可以运行容器时加载 GPU 驱动
LABEL com.nvidia.volumes.needed="nvidia_driver"

