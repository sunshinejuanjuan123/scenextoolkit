#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/02/14 17:29:35
@Desc:

Create a python cli for aoss access

'''

import os
import click

from scenextoolkit.utils.aoss import WarpedClient

ADS_PATH = "/mnt/iag/zhangjiahao1/trellis_ws/scenextoolkitsdk/ads-cli"


@click.group()
def cli():
    pass


@cli.command()
@click.argument('src')
@click.argument('dst')
@click.option('--extra', default="")
def copy(src, dst, extra):
    client = WarpedClient()
    src = client.get_ads_addr(src)
    dst = client.get_ads_addr(dst)
    cmd = "{CLI} --https {extra} cp {src} {dst}".format(CLI=ADS_PATH, src=src, dst=dst, extra=extra)
    os.system(cmd)


@cli.command()
@click.argument('src')
@click.argument('dst')
@click.option('--extra', default="")
def sync(src, dst, extra):
    client = WarpedClient()
    src = client.get_ads_addr(src)
    dst = client.get_ads_addr(dst)
    cmd = "{CLI} --https {extra} sync {src} {dst}".format(CLI=ADS_PATH, src=src, dst=dst, extra=extra)
    os.system(cmd)


@cli.command()
@click.argument('src')
@click.argument('dst')
def demo(src, dst):
    client = WarpedClient()
    src = client.get_ads_addr(src)
    dst = client.get_ads_addr(dst)
    cmd = "{CLI} cp {src} {dst}".format(CLI=ADS_PATH, src=src, dst=dst)
    print(cmd)


@cli.command()
@click.argument('address')
def remove(address):
    client = WarpedClient()
    address = client.get_ads_addr(address)
    cmd = "{CLI} --https --dryrun --deleteSrc cp {address} ./".format(CLI=ADS_PATH, address=address)
    os.system(cmd)


if __name__ == '__main__':
    cli()
