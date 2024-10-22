#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/10/15 11:19:43
@Desc:

'''

from scenextoolkit.logcasechecker import CaseChecker
import argparse

def main():

    # logcasechecker -i agent_list.json -o agent_list_output.json -d agent_list_default.json -u agent_list_update.json
    parser = argparse.ArgumentParser(prog='Case Checker for AgentList')
    parser.add_argument('-i', '--input', default='input.json', help='input agentlist')
    parser.add_argument('-o', '--output', default='output.json', help='output agentlist')
    parser.add_argument('-d', '--default', help='default agentlist')
    parser.add_argument('-u', '--update', help='update agentlist')
    args = parser.parse_args()
    CaseChecker().run(args)
    