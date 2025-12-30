#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2024-12-04 16:14:27
@Desc: 
"""

import os
import json
import yaml


def load_yaml(yaml_path: str):
    with open(yaml_path, 'r') as f:
        return yaml.load(f, Loader=yaml.FullLoader)


def load_json(json_path: str):
    with open(json_path, 'r') as f:
        return json.load(f)


def save_json(json_path: str, data, indent=None):
    with open(json_path, 'w') as f:
        json.dump(data, f, indent=indent)


def load_jsonl(jsonl_path: str):
    with open(jsonl_path, 'r') as f:
        return [json.loads(line) for line in f]


def save_line_to_jsonl(jsonl_path: str, data, mode='a'):
    with open(jsonl_path, mode) as f:
        f.write(json.dumps(data) + '\n')


def get_yaml_dict_from_json(json_path: str) -> dict:
    casename = os.path.splitext(os.path.basename(json_path))[0]
    data = load_json(json_path)
    return {casename: data}


def load_dict_data(data_path: str) -> list:
    if data_path.endswith('.json'):
        data = load_json(data_path)
        if isinstance(data, dict):
            return [data]
        elif isinstance(data, list):
            return data
        else:
            raise ValueError(f'json data should be dict or list, but got {type(data)}. File: {data_path}')
    elif data_path.endswith('.yaml'):
        return list(load_yaml(data_path).values())
    elif data_path.endswith('.jsonl'):
        return load_jsonl(data_path)
    else:
        data = json.loads(data_path)
        assert isinstance(data, dict)
        return [data]
