import torch
from model import VehicleReIDModel

dino_model = torch.hub.load('facebookresearch/dinov2', 'dinov2_vitl14')
model = torch.load("epoch_9000.ckpt")
torch.save(model.state_dict(), "epoch_9000.pth")