from pathlib import Path
import random
import os
from io import BytesIO

import cv2
from PIL import Image
from torchvision.transforms import v2

import torch
from torch import nn
import torch.nn.functional as F
import torch.utils

import numpy as np

from scenextoolkit.utils.aoss import WarpedClient

class TripletLoss(nn.Module):
    def __init__(self, margin=0.3):
        super(TripletLoss, self).__init__()
        self.loss_fn = nn.TripletMarginLoss(margin=margin)

    def forward(self, anchor, positive, negative):
        return self.loss_fn(anchor, positive, negative)

def batch_semi_hard_mining(embeddings, labels, margin=0.3):
    """
    在 batch 内进行 semi-hard mining
    :param embeddings: (batch_size, feature_dim)  每个样本的特征向量
    :param labels: (batch_size,) 每个样本的标签 (车辆 ID)
    :param margin: semi-hard 负样本的阈值
    :return: 选定的正样本索引 & 负样本索引
    """
    batch_size = embeddings.shape[0]
    
    # 计算 batch 内两两之间的 L2 距离矩阵 (batch_size, batch_size)
    distance_matrix = torch.cdist(embeddings, embeddings, p=2)
    
    positives, negatives = [], []
    
    for i in range(batch_size):
        anchor_label = labels[i]
        anchor_distances = distance_matrix[i]  # 取第 i 个样本到 batch 内所有样本的距离
        
        # 选择正样本（最近的同 ID）
        positive_mask = labels == anchor_label
        positive_mask[i] = False  # 不能选自己
        positive_indices = torch.where(positive_mask)[0]
        
        if len(positive_indices) > 0:
            positive_idx = positive_indices[torch.argmin(anchor_distances[positive_indices])]
        else:
            continue  # 没有正样本，跳过
        
        # 选择 semi-hard 负样本
        negative_mask = labels != anchor_label
        negative_indices = torch.where(negative_mask)[0]
        
        if len(negative_indices) > 0:
            positive_distance = anchor_distances[positive_idx]
            
            # 选择满足 semi-hard 条件的负样本 (在正样本距离 + margin 之间)
            semi_hard_negatives = negative_indices[
                (anchor_distances[negative_indices] > positive_distance) &
                (anchor_distances[negative_indices] < positive_distance + margin)
            ]

            if len(semi_hard_negatives) > 0:
                negative_idx = semi_hard_negatives[torch.randint(len(semi_hard_negatives), (1,))].item()
            else:
                # 没有找到 semi-hard 负样本，选择最近的负样本
                negative_idx = negative_indices[torch.argmin(anchor_distances[negative_indices])]
            
            positives.append(positive_idx)
            negatives.append(negative_idx)

    return positives, negatives

def glob_images(path):
    """Find all image files in path"""
    if not isinstance(path, Path):
        path = Path(path)
    return (
        list(path.rglob("frame_*.jpg"))
        + list(path.rglob("frame_*.JPG"))
        + list(path.rglob("frame_*.jpeg"))
        + list(path.rglob("frame_*.png"))
        + list(path.rglob("frame_*.bmp"))
    )

class ClipRGBTransform:
    def __init__(self, min_val=0.0, max_val=1.0):
        self.min_val = min_val
        self.max_val = max_val
        
    def __call__(self, img):
        img_tensor = torch.clamp(img, self.min_val, self.max_val)
        return img_tensor


class DummyDataset(torch.utils.data.Dataset):
    def __init__(self, vehicle_paths, sample_veh, sample_img):
        self.vehicles = [str(p).split("/")[-1] for p in vehicle_paths]
        self.sample_vehicle = sample_veh
        self.sample_image = sample_img
        
        normalize = v2.Normalize(mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225])
        preprocess = v2.Compose([
            v2.Resize(256, interpolation=3, antialias=False),
            v2.CenterCrop(224),
            v2.ToDtype(torch.float32, scale=True),

            # augument
            v2.RandomHorizontalFlip(p=0.5),       # 随机水平翻转
            # v2.RandomCrop((224, 224), padding=10),# 随机裁剪
            v2.ColorJitter(brightness=0.5, contrast=0.5, saturation=0.5, hue=0.1),  # 颜色扰动
            # v2.RandomGrayscale(p=0.1),            # 10% 概率转为灰度
            # v2.GaussianBlur(kernel_size=(5, 9), sigma=(0.1, 5)),  # 随机高斯模糊
            v2.RandomErasing(p=0.2, scale=(0.02, 0.1), ratio=(0.3, 3.3)),  # PyTorch 自带遮挡

            ClipRGBTransform(0, 1),
            normalize,
        ])

        self.preprocess = preprocess
        self.client = None
        self.list_cache = {}

    def augment_image(self, image):
        pass

    def get_batch(self):
        if not isinstance(self.client, WarpedClient):
            self.client = WarpedClient()

        batch_vehicles = random.sample(self.vehicles, self.sample_vehicle)
        batch_images = []
        batch_label = []
        for id, vehicle in enumerate(batch_vehicles):
            if not vehicle in self.list_cache:
                imgs = [os.path.join("private_cloud:s3://dataset_3drealcar", vehicle, p) for p in self.client.list(os.path.join("private_cloud:s3://dataset_3drealcar", vehicle) + "/") if p.startswith("frame") and p.endswith(".jpg")]
                self.list_cache[vehicle] = imgs
            else:
                imgs = self.list_cache[vehicle]
                
            if len(imgs) < self.sample_image:
                continue
            img_names = random.sample(imgs, self.sample_image)
            batch_images += [self.load_img(img) for img in img_names]
            batch_label += [id] * self.sample_image

        batch_images = torch.cat(batch_images, dim=0)
        
        return batch_images, batch_label

    def load_img(self, img_path):
        # 使用 torchvision 加载图像
        
        img = v2.functional.to_image(self.load_numpy_image(img_path))
        img = self.preprocess(img)

        return img[None, ...]
    
    def load_numpy_image(self, s3_path):
        """
        Loads a numpy image from S3.
        """
        img = Image.open(BytesIO(self.client.get(s3_path)))
        return img
    
    def __len__(self):
        return len(self.vehicles)
    
    def __getitem__(self, idx):
        try:
            return self.get_batch()
        except Exception as e:
            print(e)
            return self.__getitem__(idx)
