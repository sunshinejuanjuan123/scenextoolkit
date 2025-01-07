#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-07 15:21:51
@Desc: 
"""
import os
import torch
import numpy as np
from scenextoolkit.scenemetric.model.twinlitenet.model import TwinLiteNet as BaseNet


class TwinLiteNet:
    def __init__(self, model: str = None) -> None:

        if model is None:
            model = os.path.join(os.path.dirname(__file__), 'best.pth')

        self._model = BaseNet()
        self._model = torch.nn.DataParallel(self._model)
        self._model = self._model.cuda()
        self._model.load_state_dict(torch.load(model))
        self._model.eval()

    def predict(self, image):
        self._img = image

        self._img = self._img[:, :, ::-1].transpose(2, 0, 1)
        self._img = np.ascontiguousarray(self._img)
        self._img = torch.from_numpy(self._img)
        self._img = torch.unsqueeze(self._img, 0)  # add a batch dimension
        self._img = self._img.cuda().float() / 255.0
        self._img = self._img.cuda()

        with torch.no_grad():
            img_out = self._model(self._img)

        x0 = img_out[0]
        x1 = img_out[1]

        _, da_predict = torch.max(x0, 1)
        _, ll_predict = torch.max(x1, 1)

        self.DA = da_predict.byte().cpu().data.numpy()[0]*255
        self.LL = ll_predict.byte().cpu().data.numpy()[0]*255

        return self.DA, self.LL
