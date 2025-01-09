#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/09 10:16:18
@Desc:

'''

import os
import argparse

from logxmining.miner import E2EUnisceneLogMiner
from logxmining.config.common import config


def _get_logx_args_from_list(args_list: list):
    """
    get args from list
    """
    parser = argparse.ArgumentParser(formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--case_dir', '-d', type=str, required=True, help='bag file dirpath')
    parser.add_argument('--output_dir', '-o', type=str, default='default', help='output file dir, default is case dir')
    parser.add_argument('--mode', '-m', type=str, required=True, help='mode selected')
    parser.add_argument('--clean_flag', '-c', type=str, default='True', help='whether clean the origin trajectory data')
    parser.add_argument('--status_dir', '-t', type=str, default='default', help='status file dir, default is output dir')
    parser.add_argument('--map-folder', type=str, default='/home/sensetime/logx_mining/data/map_resources', help='map file dir, default is map dir in docker')
    parser.add_argument('--debug_mode', '-dm', type=int, default=0, help='1 for debug; default 0')
    parser.add_argument('--step', type=str, default='all', help='step for mining; 1 for mining; 2 for openx generation; all for both')
    parser.add_argument('--raw-bag-mode', '-r', action='store_true', default=False, help='use to mine raw bag without cutting')
    parser.add_argument('--manual-generation-mode', action='store_true', default=False, help='generate case without tag mining')
    parser.add_argument('--manual-generation-starttime', action='store', type=int, default=0, help='generate case start time relative to bag start time / s')
    parser.add_argument('--manual-generation-endtime', action='store', type=int, default=0, help='generate case end time relative to bag start time / s')
    parser.add_argument('--ignore-case-check', action='store_true', default=False, help='use to transform bag to openx by force without check anything')
    parser.add_argument('--store-plannerGt', '-p', action='store_true', default=False, help='whether store plannerGt data')
    parser.add_argument('--downsample-semantic-vector-interval', type=int, default=1, help='>=1, when store plannerGt data')
    parser.add_argument('--timezone', type=str, default=None, help='set timezone str in pytz.all_timezones')
    parser.add_argument('--general-config', type=str, default="{}", help='config dict in jsonstr format')

    args = parser.parse_args(args_list)

    return args


def generate_e2e_uniscene(root_path: str):
    """
    generate e2e uniscene log case
    """
    arg_list = []
    arg_list.append("-d")
    arg_list.append("")
    arg_list.append("-m")
    arg_list.append("")

    args = _get_logx_args_from_list(arg_list)

    args.case_dir = os.path.join(root_path, "plannerGt")
    args.output_dir = os.path.join(root_path, "log")
    args.mode = "E2E"
    args.debug_mode = 1
    args.store_plannerGt = True

    config.SAVE_PLANNERGT_FOLDER = os.path.join(root_path, "plannerGt")
    config.SAVE_SIMOPENX_FOLDER = os.path.join(root_path, "simOpenx")
    config.ZIP_OUTPUT_SIMOPENX_FILE = False

    miner = E2EUnisceneLogMiner(
        args,
        uniscene_path=os.path.join(root_path, "plannerGt", "unisceneproto.json"),
        hdmap_path=os.path.join(root_path, "pilotGtParser", "clip_hdmap.json")
    )
    miner.run()

    # zip_file = os.popen(f"find {args.output_dir} -name *simopenx.zip").read().strip()
    # dst_path = os.path.join(args.output_dir, "simopenx")
    # os.system(f"unzip -o {zip_file} -d {dst_path}")


if __name__ == "__main__":
    root_path = "/data/e2e/test_uniscene/2024_09_09_13_05_01_pilotGtParser"

    generate_e2e_uniscene(root_path)
