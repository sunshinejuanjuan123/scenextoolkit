#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/10/24 14:30:51
@Desc:

'''

import os
import json
import zipfile
from easydict import EasyDict
from tempfile import TemporaryDirectory

from scenextoolkit.logcasechecker.casecheck_util import CaseChecker


def checker(root_path, agent_list_default, agent_list_update):
    case_list_path = os.path.join(root_path, 'case_list.json')
    case_checker = CaseChecker()
    with open(case_list_path, 'r') as f:
        case_list = json.load(f)

    for case in case_list:
        with TemporaryDirectory() as temp_dir:
            zip_path = os.path.join(root_path, case + '.zip')
            with zipfile.ZipFile(zip_path, 'r') as z:
                z.extractall(temp_dir)

            agent_list = os.path.join(temp_dir, "agent_list.json")
            case_checker.checker(agent_list, agent_list, agent_list_default, agent_list_update)

            with zipfile.ZipFile(zip_path, 'w', zipfile.ZIP_DEFLATED) as output_zip:
                for root, dirs, files in os.walk(temp_dir):
                    for file in files:
                        file_path = os.path.join(root, file)
                        # 将文件添加到 zip 中，相对路径为 output_dir 的相对路径
                        output_zip.write(file_path, file_path.split(temp_dir)[-1])


def arg_parse():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("-i", "--case_path", type=str, help="input dir of case_path")
    parser.add_argument('-d', '--default', help='default agentlist')
    parser.add_argument('-u', '--update', help='update agentlist')

    args = parser.parse_args()
    return args

    # hdmap_path: str = None,
    # default_light_color: str = None,
    # default_light_time: int = None,


def main():
    args = arg_parse()

    checker(args.case_path, args.default, args.update)


if __name__ == '__main__':
    # # 使用示例
    # python scenextoolkit/logcasechecker/v2x_casechacker.py -i case -d test/data/agent_list_default.json -u test/data/agent_list_update.json
    main()
