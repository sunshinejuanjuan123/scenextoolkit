import os
import time
import tqdm

import torch

from data import TripletLoss, batch_semi_hard_mining, DummyDataset
from model import VehicleReIDModel

def main():
    # torch.multiprocessing.set_start_method('forkserver')
    
    dino_model = torch.hub.load('facebookresearch/dinov2', 'dinov2_vitl14').cuda()
    model = VehicleReIDModel(dino_model).cuda()
    triplet_loss = TripletLoss(margin=0.3).cuda()
    optimizer = torch.optim.Adam(model.parameters(), lr=1e-4)
    root = "/mnt/hdd1/3dRealCar/dataset"
    vehicles = []
    for date in os.listdir(root):
        for vehicle in os.listdir(os.path.join(root, date)):
            vehicles.append(os.path.join(root, date, vehicle))
    dataset = DummyDataset(vehicles, 16, 4)
    dataloader = torch.utils.data.DataLoader(dataset, batch_size=1, prefetch_factor=2, shuffle=False, num_workers=16, pin_memory=True, persistent_workers=True)
    dataloader_iter = iter(dataloader)
    for epoch in tqdm.tqdm(range(10001)):
        try:
            imgs, labels = next(dataloader_iter)
        except StopIteration:
            dataloader_iter = iter(dataloader)
            imgs, labels = next(dataloader_iter)
        imgs = imgs.cuda().squeeze(0)
        # imgs, labels = dataset.get_batch()
        optimizer.zero_grad()
        labels = torch.tensor(labels).cuda()
        torch.cuda.synchronize()
        embeddings = model(imgs)
        torch.cuda.synchronize()
        positives, negatives = batch_semi_hard_mining(embeddings, labels)
        positives = torch.tensor(positives).cuda()
        negatives = torch.tensor(negatives).cuda()
        loss = triplet_loss(embeddings, embeddings[positives], embeddings[negatives])
        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), max_norm=1.0)
        optimizer.step()
        if epoch % 10 == 0:
            print(loss)
            if epoch % 1000 == 0:
                torch.save(model, "/mnt/hdd1/render/dino_reid/epoch_{}.ckpt".format(epoch))

if __name__ == "__main__":
    # import pyinstrument

    # profiler = pyinstrument.Profiler()
    # profiler.start()
    # try:
    main()
    # finally:
    #     profiler.stop()
    #     print(profiler.output_text(unicode=True, color=True))