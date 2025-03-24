#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/04 17:42:43
@Desc:

'''
from scenextoolkit.sceneconverter.papgt2uniscene import convert, download, upload
from scenextoolkit.config.sceneconverter import update_productline
from scenextoolkit.config.common import CommonSettings


def main():
    import argparse

    parser = argparse.ArgumentParser(description='Convert papgt to uniscenes')
    parser.add_argument('--download', '-d', action='store_true', help='Download papgt dataset')
    parser.add_argument('--convert', '-c', action='store_true', help='Convert papgt to uniscenes')
    parser.add_argument('--output', '-o', type=str, default='./', help='Path to save destination')
    parser.add_argument('--input', '-i', type=str, default='./', help='Path to deliver file (in .yaml .json .jsonl)')
    parser.add_argument('--aoss-config', '-a', type=str, default=CommonSettings.aoss_conf, help='Path to aoss config file (in .conf)')
    parser.add_argument('--multi-thread', '-m', action='store_true', help='Whether to use multi thread')
    parser.add_argument('--s3-path', '-s', type=str, default="", help='Upload converted uniscenes to aoss')
    parser.add_argument('--upload', '-u', action='store_true', help='Upload converted uniscenes to aoss')
    parser.add_argument('--productline', '-p', type=str, default="",
                        help='Update productline default、zhiji_papgt、zhiji_papgt_prelabel、zhiji_papgt_prelabel_old',
                        choices=["", "default", "zhiji_papgt", "zhiji_papgt_prelabel", "zhiji_papgt_prelabel_old", "papgt_prelabel"])
    parser.add_argument('--scenario-filter', '-sf', type=str, nargs='+', action='store', required=False, default=[],
                        help='e.g. daytime')

    args = parser.parse_args()
    update_productline(args.productline, args.scenario_filter)

    if args.download:
        download(args.input, args.output, args.aoss_config, args.multi_thread)

    if args.convert:
        convert(args.output, args.multi_thread, args.s3_path)

    if args.upload:
        upload(args.aoss_config, args.output, args.s3_path, args.multi_thread)


if __name__ == "__main__":
    main()
