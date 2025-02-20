#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/02/14 17:29:35
@Desc:

Create a python cli for aoss access

'''
import click

from scenextoolkit.utils.aoss import WarpedClient


@click.group()
def cli():
    pass


@cli.command()
@click.argument('address')
def list(address):
    client = WarpedClient()
    for item in client.list(address):
        click.echo(item)


@cli.command()
@click.argument('src')
@click.argument('dst')
@click.option('-r', '--recursive', is_flag=True)
def copy(src, dst, recursive):
    client = WarpedClient()
    client.aws_copy(src, dst, recursive)


@cli.command()
@click.argument('src')
@click.argument('dst')
def sync(src, dst):
    client = WarpedClient()
    client.aws_sync(src, dst)


@cli.command()
@click.argument('src')
@click.option('-r', '--recursive', is_flag=True)
def remove(src, recursive):
    client = WarpedClient()
    client.aws_remove(src, recursive)


if __name__ == '__main__':
    cli()
