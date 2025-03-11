import torch
import torch.nn as nn


class VehicleReIDModel(nn.Module):
    def __init__(self, dino_model, feature_dim=128):
        super().__init__()
        self.dino = dino_model  # DINO 作为 Backbone
        for param in self.dino.parameters():
            param.requires_grad = False  # 冻结 DINO
        self.fc = nn.Linear(1024, feature_dim)  # 线性层降维 (DINO 输出 -> 128D)
        self.bn = nn.BatchNorm1d(feature_dim)
        self.relu = nn.ReLU()

    def forward(self, x):
        with torch.no_grad():  # DINO 不计算梯度
            x = self.dino(x)
        x = self.fc(x)
        x = self.bn(x)
        x = self.relu(x)
        return x


if __name__ == "__main__":
    dino_model = torch.hub.load('facebookresearch/dinov2', 'dinov2_vitl14').cuda()
    model = VehicleReIDModel(dino_model).cuda()

    random_input = torch.rand(10, 3, 224, 224).cuda()
    print(model(random_input).shape)
