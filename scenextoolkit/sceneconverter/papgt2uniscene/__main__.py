#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/04 17:42:43
@Desc:

'''
from scenextoolkit.sceneconverter.papgt2uniscene import convert, download, upload


def main():
    import argparse

    parser = argparse.ArgumentParser(description='Convert papgt to uniscenes')
    parser.add_argument('--download', '-d', action='store_true', help='Download papgt dataset')
    parser.add_argument('--convert', '-c', action='store_true', help='Convert papgt to uniscenes')
    parser.add_argument('--output', '-o', type=str, default='./', help='Path to save destination')
    parser.add_argument('--input', '-i', type=str, default='./', help='Path to deliver file (in .yaml .json .jsonl)')
    parser.add_argument('--aoss_config', '-a', type=str, default='~/aoss.conf', help='Path to aoss config file (in .conf)')
    parser.add_argument('--multi_thread', '-m', action='store_true', help='Whether to use multi thread')
    parser.add_argument('--s3_path', '-s', type=str, default=None, help='Upload converted uniscenes to aoss')
    parser.add_argument('--upload', '-u', action='store_true', help='Upload converted uniscenes to aoss')

    args = parser.parse_args()

    if args.download:
        download(args.input, args.output, args.aoss_config, args.multi_thread)

    if args.convert:
        convert(args.output, args.multi_thread, args.s3_path)

    if args.upload:
        upload(args.aoss_config, args.output, args.s3_path, args.multi_thread)


if __name__ == "__main__":
    main()
