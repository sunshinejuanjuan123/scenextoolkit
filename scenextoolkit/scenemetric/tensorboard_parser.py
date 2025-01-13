#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/01/08 16:01:52
@Desc:

Tensorboard log parser for 3dgs

'''
import os
# import numpy as np
import pandas as pd
import yaml

from tensorboard.backend.event_processing.event_accumulator import EventAccumulator


def tabulate_events(dpath, dtarget_path):

    summary_iterators = [EventAccumulator(os.path.join(dpath, dname)).Reload() for dname in os.listdir(dpath)]

    events_dict = {}

    tag_set = set()

    for it in summary_iterators:

        if not os.path.exists(os.path.join(it.path, "events.out.tfevents.1736440082.pt-fb218b6b35f2498ca80837dfd39f067d-worker-0.16.0")):
            continue
        tags = it.Tags()['scalars']
        tag_set = tag_set.union(tags)

        it_dict = events_dict[it.path] = {}
        max_step = 0
        for tag in tags:
            it_dict[tag] = it.Scalars(tag)[-1].value
            max_step = max(max_step, it.Scalars(tag)[-1].step)

        it_dict['steps'] = max_step

        config_yml = yaml.load(open(os.path.join(it.path, "config.yml"), "r"), Loader=yaml.BaseLoader)  # load as dict
        it_dict['dataset'] = os.path.join(*config_yml["pipeline"]["datamanager"]["dataparser"]["data"])
    pd.DataFrame.from_dict(events_dict).transpose()[["dataset", "steps", "Eval Images Metrics/psnr",
                                                    "Eval Images Metrics/ssim", "Eval Images Metrics/lpips"]
                                                    ].rename(columns={"Eval Images Metrics/psnr": "PSNR",
                                                                      "Eval Images Metrics/ssim": "SSIM",
                                                                      "Eval Images Metrics/lpips": "LPIPS"}
                                                             ).to_csv(dtarget_path, index_label='idx')


def run_tb(input_path):
    metric_path = os.path.join(input_path, 'metric')
    csv_path = os.path.join(input_path, 'metric', 'training.csv')
    tabulate_events(metric_path, csv_path)


if __name__ == '__main__':
    input_path = '/data/pvbconverter_18_3dgs/2024_07_05_14_59_49_j6eGtParser/metric/'
    csv_path = '/data/pvbconverter_18_3dgs/2024_07_05_14_59_49_j6eGtParser/metric/3dgs/training.csv'
    tabulate_events(input_path, csv_path)
