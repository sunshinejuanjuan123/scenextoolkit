#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2024-12-31 16:09:33
@Desc: 
"""

import json

from mapxtoolkit.utils.transform import Transform


def load_json(hdmap_path: str) -> dict:
    with open(hdmap_path, "r") as file:
        data = json.load(file)
    return data


def save_json(data: dict, hdmap_path: str) -> dict:
    with open(hdmap_path, 'w') as f:
        json.dump(data, f, separators=(',', ':'))


def get_transform(map_data: dict) -> Transform:
    origin = map_data['value0']['header']['origin']

    return Transform(origin_lon=origin['lon'],
                     origin_lat=origin['lat'],
                     origin_height=origin.get('height', 0))


tf2 = Transform(121.64797284, 31.1510595429, 0)


def prepare_point(point: dict, tf: Transform):
    """
    处理包含 x 和 y 的点的字典。
    :param point: 包含键 'x' 和 'y' 的字典
    """
    x, y, z = tf2.LLH2ENU(tf.GCJ2WGS(tf.ENU2LLH([point['x'], point['y'], point.get('z', 0)])))
    point.update({"x": x, "y": y, "z": z})


def process_nested(data, tf: Transform):
    """
    递归处理嵌套的 JSON 数据。
    :param data: 输入的 JSON 数据，可以是字典、列表或其他类型。
    """
    if isinstance(data, dict):
        if "x" in data and "y" in data and len(data) <= 3:
            prepare_point(data, tf)
        else:
            for key, value in data.items():
                process_nested(value, tf)

    elif isinstance(data, list):
        for item in data:
            process_nested(item, tf)


def main(map_path: str, save_path: str = None):
    map_data = load_json(map_path)
    tf = get_transform(map_data)
    process_nested(map_data, tf)

    if save_path is None:
        save_path = map_path.replace(".json", ".tmp.conv.json")
    map_data['value0']['header']['origin'] = {"lon": 121.64797284, "lat": 31.1510595429, "height": 0}
    save_json(map_data, save_path)


if __name__ == "__main__":
    filename = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/hdmap.tmp.json"
    main(filename)
