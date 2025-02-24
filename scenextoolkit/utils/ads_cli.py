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

ADS_PATH = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/ads-cli"


@click.group()
def cli():
    pass


@cli.command()
@click.argument('src')
@click.argument('dst')
def copy(src, dst):
    client = WarpedClient()
    src = client.get_ads_addr(src)
    dst = client.get_ads_addr(dst)
    cmd = "{CLI} --https cp {src} {dst}".format(CLI=ADS_PATH, src=src, dst=dst)
    os.system(cmd)


@cli.command()
@click.argument('src')
@click.argument('dst')
def sync(src, dst):
    client = WarpedClient()
    src = client.get_ads_addr(src)
    dst = client.get_ads_addr(dst)
    cmd = "{CLI} --https sync {src} {dst}".format(CLI=ADS_PATH, src=src, dst=dst)
    os.system(cmd)


@cli.command()
@click.argument('address')
def remove(address):
    client = WarpedClient()
    address = client.get_ads_addr(address)
    cmd = "{CLI} --https --dryrun --deleteSrc cp {address} ./".format(CLI=ADS_PATH, address=address)
    os.system(cmd)


if __name__ == '__main__':
    cli()
