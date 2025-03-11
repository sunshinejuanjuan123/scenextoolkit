import os
from pathlib import Path

import cv2
import torch
import numpy as np
from PIL import Image

import faiss

from scenextoolkit.sceneminer.model import VehicleReIDModel
from scenextoolkit.utils.aoss import WarpedClient


class DinoFeatureExtractor:

    def __init__(self) -> None:
        # 直接从 torch.hub 加载 DINOv2-L 模型
        model = torch.hub.load('facebookresearch/dinov2', 'dinov2_vitl14').cuda()
        model = torch.load("scenextoolkit/sceneminer/epoch_10000.ckpt")
        model.eval()  # 设置为评估模式
        self.model = model

    def load_img(self, img_path):
        # 使用 torchvision 加载图像
        from torchvision import transforms as T
        normalize = T.Normalize(mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225])
        preprocess = T.Compose([
            T.Resize(256, interpolation=T.InterpolationMode.BICUBIC),
            T.CenterCrop(224),
            normalize,
        ])
        img = preprocess(T.ToTensor()(Image.open(img_path)))

        return img[None, ...].cuda()

    def extract_feats(self, img):
        # 使用 DINOv2-L 模型提取图像特征
        with torch.no_grad():
            feats = self.model(img).squeeze().cpu().numpy()

        return feats

    @staticmethod
    def normalize_feature(feature):
        return feature / np.linalg.norm(feature)

    # def img_augumentation(self, img):
    #     # TODO: 实现图像增强功能，如随机裁剪、翻转等
    #     trans = torchvision.transforms.Compose([
    #         torchvision.transforms.RandomResizedCrop(224, scale=(0.5, 2.0)),
    #         torchvision.transforms.RandomHorizontalFlip(),
    #     ])

    def glob_images(self, path):
        """Find all image files in path"""
        if not isinstance(path, Path):
            path = Path(path)
        return (
            list(path.rglob("frame_*.jpg"))
            + list(path.rglob("frame_*.png"))
            # list(path.rglob("*.jpg"))
            # + list(path.rglob("*.JPG"))
            # + list(path.rglob("*.jpeg"))
            # + list(path.rglob("*.png"))
            # + list(path.rglob("*.bmp"))
        )


class FaissMatcher:
    def __init__(self):
        self.index = faiss.IndexFlatIP(128)
        self.K = 10
        self.thres = 0.
        self.mapping = []

    def add(self, feats, img_name):
        feats = self.preprocess(feats)
        self.index.add(feats)
        self.mapping.append(img_name)

    def search(self, feats):
        feats = self.preprocess(feats)
        scores, indices = self.index.search(feats, min(self.K, self.index.ntotal))
        scores = scores.flatten()
        indices = indices.flatten()
        return [self.mapping[i] for i_score, i in enumerate(indices) if scores[i_score] > self.thres]

    def preprocess(self, feats):
        if len(feats.shape) == 1:
            feats = np.expand_dims(feats, axis=0)
        return feats

    def save(self, path):
        faiss.write_index(self.index, str(path))
        with open(str(path) + ".mapping", "wb") as f:
            np.save(f, self.mapping)

    def load(self, path):
        self.index = faiss.read_index(str(path))
        with open(str(path) + ".mapping", "rb") as f:
            self.mapping = np.load(f).tolist()

    def is_recorded(self, img_path):
        return img_path in self.mapping


from io import BytesIO


def load_numpy_image(client, s3_path):
    """
    Loads a numpy image from S3.
    """
    img = BytesIO(client.get(s3_path))
    return img


class thread_loader:
    """
    Loads images in a separate thread to prevent blocking.
    """

    def __init__(self):
        self.client = WarpedClient()

    def load_img(self, img_path):
        return np.array(Image.open(load_numpy_image(self.client, img_path)))


if __name__ == "__main__":
    import tqdm
    import random

    import pyinstrument

    import time
    from multiprocessing import Pool, Manager

    _client = None

    def init_worker():
        global _client
        if _client is None:
            _client = WarpedClient()

    def fetch_vehicle_img(vehicle):
        global _client
        client = _client
        imgs = [os.path.join("private_cloud:s3://dataset_3drealcar", vehicle, p)
                for p in client.list(os.path.join("private_cloud:s3://dataset_3drealcar", vehicle) + "/") if p.startswith("frame") and p.endswith(".jpg")]
        imgs = random.sample(imgs, 10)
        image_files = [load_numpy_image(client, img) for img in imgs]
        return image_files, imgs

    profiler = pyinstrument.Profiler()
    profiler.start()

    try:
        extractor = DinoFeatureExtractor()
        matcher = FaissMatcher()
        client = WarpedClient()

        record_path = "/data/pvbconverter_zhiji_demogt/2024-12-25-08-31-30_pilotGtParser/sceneMiner/record.bin"
        if os.path.exists(record_path):
            matcher.load(record_path)

        root = "/run/user/840512375/gvfs/sftp:host=10.151.149.52/mnt/hdd1/3dRealCar/dataset"
        vehicles = []
        for date in os.listdir(root):
            for vehicle in os.listdir(os.path.join(root, date)):
                vehicles.append(vehicle)

        with Manager() as manager:
            result_queue = manager.Queue(maxsize=20)
            with Pool(processes=8, initializer=init_worker) as executor:
                async_results = [executor.apply_async(fetch_vehicle_img, (vehicle,), callback=result_queue.put) for vehicle in vehicles]

                with tqdm.tqdm(desc="Processing", total=len(async_results)) as pbar:
                    while (not all(res.ready() for res in async_results) or not result_queue.empty()) and len(async_results) > 0:
                        for res in async_results:
                            if res.ready():
                                del async_results[async_results.index(res)]
                        if not result_queue.empty():
                            image_files, imgs = result_queue.get()
                            for img, image_file in zip(imgs, image_files):
                                if matcher.is_recorded(img):
                                    continue
                                feats = extractor.extract_feats(extractor.load_img(image_file))
                                # feats = extractor.normalize_feature(feats)
                                matcher.add(feats, img)
                            pbar.update(1)
                        else:
                            time.sleep(0.1)  # 等待队列有结果

        # for vehicle in tqdm.tqdm(vehicles[:200]):
        #     vehicle = vehicle.split("/")[-1]
        #     if matcher.is_recorded(vehicle):
        #         continue
        #     imgs = [os.path.join("private_cloud:s3://dataset_3drealcar", vehicle, p)
        #             for p in client.list(os.path.join("private_cloud:s3://dataset_3drealcar", vehicle) + "/") if p.startswith("frame") and p.endswith(".jpg")]
        #     if len(imgs) == 0:
        #         continue
        #     for img in imgs[:1]:
        #         feats = extractor.extract_feats(extractor.load_img(load_numpy_image(client, img)))
        #         # feats = extractor.normalize_feature(feats)
        #         matcher.add(feats, img)

        # img_path = "/run/user/840512375/gvfs/sftp:host=10.151.149.52/mnt/hdd1/3dRealCar/dataset/0-200"
        # for vehicle in tqdm.tqdm(os.listdir(img_path)):
        #     vehicle_path = os.path.join(img_path, vehicle)
        #     if matcher.is_recorded(vehicle_path):
        #         continue
        #     for img in extractor.glob_images(vehicle_path)[:1]:
        #         feats = extractor.extract_feats(extractor.load_img(img))
        #         # feats = extractor.normalize_feature(feats)
        #         matcher.add(feats, img)

        # query_img = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/demo/cv/dino_test/ref_image.png"
        query_img = "demo/cv/dino_test/1735086750.8409998_left_rear_camera.png"
        # query_img = "/run/user/840512375/gvfs/sftp:host=10.151.149.52/mnt/hdd1/3dRealCar/dataset/200-400/2024_04_10_18_15_38/frame_00750.jpg"
        feats = extractor.extract_feats(extractor.load_img(query_img))
        # feats = extractor.normalize_feature(feats)
        print(matcher.search(feats))

    finally:
        matcher.save(record_path)
        profiler.stop()
        print(profiler.output_text(unicode=True, color=True))
