#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2024-08-12 10:20:09
@Desc: 

logxmining 项目中调用方式不变，维护放在 logxtoolit 项目中
"""

"""Log config"""

import os
import logging


def logger_filter(record):
    return True


def config_logging(level=logging.INFO,
                   format='\x1b[34m[SceneX] %(asctime)s %(levelname)s %(module)s:\x1b[0m %(message)s',
                   datefmt='%m%d %H:%M:%S'
                   ) -> None:
    """Config logging"""
    logging.basicConfig(
        level=level,
        format=format,
        datefmt=datefmt,
    )


config_logging()
file_formatter = logging.Formatter('[SceneX] %(asctime)s %(levelname)s %(module)s: %(message)s', datefmt='%m%d %H:%M:%S')

logger = logging.getLogger()
logger.addFilter(logger_filter)


def get_uniscene_logger(uniscene_root):
    uniscene_name = os.path.basename(uniscene_root)
    os.makedirs(os.path.join(uniscene_root, "log"), exist_ok=True)
    file_handler = logging.FileHandler(os.path.join(uniscene_root, "log/scenex.txt"))
    file_handler.setFormatter(file_formatter)
    logger = logging.getLogger(uniscene_name)

    for handler in logger.handlers:
        handler.close()

    logger.handlers.clear()
    logger.addHandler(file_handler)
    return logger
