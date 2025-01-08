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

    pd.DataFrame.from_dict(events_dict).transpose().to_csv(dtarget_path)


if __name__ == '__main__':
    input_path = "/home/SENSETIME/zhangjiahao1/Project/3dgsdev/st/output_pvb/left_front_camera/street-gaussians-ns"
    csv_path = "/home/SENSETIME/zhangjiahao1/Project/3dgsdev/st/output_pvb/left_front_camera/street-gaussians-ns.csv"
    tabulate_events(input_path, csv_path)
