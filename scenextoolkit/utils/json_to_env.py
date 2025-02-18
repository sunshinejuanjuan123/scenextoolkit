#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/02/18 11:53:01
@Desc:

'''

import json


def json_to_source_bash(json_file_path, source_bash_file_path):
    """
    将json文件转换为source_bash文件
    :param json_file_path: json文件路径
    :param source_bash_file_path: 转换后source_bash文件路径
    :return:
    """
    with open(json_file_path, 'r', encoding='utf-8') as json_file:
        config = json.load(json_file)
    with open(source_bash_file_path, 'w', encoding='utf-8') as source_bash_file:
        for key in config.keys():
            if isinstance(config[key], str):
                print("export {}=\"{}\"".format(key, config[key]), file=source_bash_file)
            elif isinstance(config[key], bool):
                print("export {}={}".format(key, str(config[key]).lower()), file=source_bash_file)
