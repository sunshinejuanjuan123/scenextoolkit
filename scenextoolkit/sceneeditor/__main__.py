#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-27 10:10:05
@Desc: 
"""

from scenextoolkit.sceneeditor.uniscene_editor import UnisceneEditor
from scenextoolkit.utils.log import logger


def main():
    import argparse

    parser = argparse.ArgumentParser(description='Convert papgt to uniscenes')
    parser.add_argument('--input', '-i', type=str, default='unisceneproto.json', required=False, help='unisceneproto to mock')
    parser.add_argument('--output', '-o', type=str, default='unisceneproto_modify.json', required=False, help='unisceneproto to save')
    parser.add_argument('--add-agent-from-ego', '-aa', type=str, nargs=3, action='store', default=None, required=False, help='基于主车轨迹偏移新增环境车: dlon dlat dyaw')
    parser.add_argument('--modify-ego', '-me', type=str, nargs=3, action='store', default=None, required=False, help='主车视角偏移: dlon dlat dyaw')

    args = parser.parse_args()

    editor = UnisceneEditor(args.input)

    if args.add_agent_from_ego is not None:
        dlon, dlat, dyaw = args.add_agent_from_ego

        def dlon_func(*args, **kwargs):
            return dlon

        def dlat_func(*args, **kwargs):
            return dlat

        def dyaw_func(*args, **kwargs):
            return dyaw

        editor.add_agent_from_ego(dlon_func=dlon_func, dlat_func=dlat_func, dyaw_func=dyaw_func)

    if args.modify_ego is not None:
        dlon, dlat, dyaw = args.modify_ego

        def dlon_func(*args, **kwargs):
            return dlon

        def dlat_func(*args, **kwargs):
            return dlat

        def dyaw_func(*args, **kwargs):
            return dyaw

        editor.modify_ego(dlon_func=dlon_func, dlat_func=dlat_func, dyaw_func=dyaw_func)

    editor.save(args.output)


if __name__ == "__main__":
    main()
