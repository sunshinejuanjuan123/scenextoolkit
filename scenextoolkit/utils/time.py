#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/03 15:17:57
@Desc:

'''

import re
import numpy as np

from typing import Union
from datetime import datetime, timedelta, timezone


def get_beijing_mstimestamp_from_gpsstr(time_str):
    """
    从字符串中获取北京时间的时间戳（毫秒级别）。

    参数:
    - time_str (str): 北京时间字符串，格式为 "2024-07-13 22:33:15.999"

    返回:
    - int: 毫秒级别的时间戳
    """
    # 定义北京时区
    beijing_tz = timezone(timedelta(hours=8))

    # 解析时间字符串为 datetime 对象
    dt = datetime.strptime(time_str, '%Y-%m-%d %H:%M:%S.%f').replace(tzinfo=beijing_tz)

    # 将 datetime 对象转换为 UTC 时间戳（毫秒级别）
    timestamp_ms = int(dt.timestamp() * 1000)

    return timestamp_ms


def get_gpsstr_from_mstimestamp(timestamp):
    """从北京时间戳转换到 GPS 时间字符串
    输入为ms
    格式: 2024-01-29-15-25-45-900
    """
    # 定义北京时区
    beijing_tz = timezone(timedelta(hours=8))

    # 将时间戳转换为 datetime 对象，并设置时区为北京时区

    dt = datetime.fromtimestamp(timestamp / 1e3, tz=beijing_tz)

    # 格式化为指定的字符串格式
    formatted_dt = dt.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]  # 去掉最后三位微秒

    return formatted_dt


def get_datetime_from_mstimestamp(timestamp):
    """从北京时间戳转换到 datetime
    输入为ms
    格式: 2024-01-29-15-25-45-900
    """
    # 定义北京时区
    beijing_tz = timezone(timedelta(hours=8))

    # 将时间戳转换为 datetime 对象，并设置时区为北京时区
    dt = datetime.fromtimestamp(timestamp / 1e3, tz=beijing_tz)

    # 格式化为指定的字符串格式
    formatted_dt = dt.strftime('%Y-%m-%d-%H-%M-%S-%f')[:-3]  # 去掉最后三位微秒

    return formatted_dt


def get_yaw_from_azimuth(azimuth):
    return np.pi / 2 - azimuth


def is_daytime(filename: str) -> Union[None, bool]:
    # 使用正则表达式解析日期和时间部分
    match = re.match(r"(\d{4})[\_\-](\d{2})[\_\-](\d{2})[\_\-](\d{2})[\_\-](\d{2})[\_\-](\d{2})", filename)

    if not match:
        return None

    # 提取小时部分
    hour = int(match.group(4))

    # 判断是否是白天（06:00–18:00）
    return 6 <= hour < 18


def test_dis_daytime():
    # 测试
    for filename in [
        "2024_11_06_19_27_41_L2_A13-003_14003_pvbGt",
        "2024_11_04_16_22_50_L2_A13-003_13948_pvbGt",
        "666"
    ]:
        print(is_daytime(filename))  # 输出 False，表示是夜晚


if __name__ == "__main__":
    test_dis_daytime()
