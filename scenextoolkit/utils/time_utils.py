#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/03 15:17:57
@Desc:

'''

from datetime import datetime, timedelta, timezone
import numpy as np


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
