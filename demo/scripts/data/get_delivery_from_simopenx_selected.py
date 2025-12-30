#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/08/07 10:20:10
@Desc:

    从手工选取qgis中获取相交的轨迹

'''


import os
import json
import glob
import json

from copy import deepcopy

from mapxtoolkit.utils.transform import Transform

from shapely.geometry import LineString, Polygon


def segment_intersects_or_inside(polygon, line2):
    polygon = Polygon([coord[:2] for coord in polygon])
    line2 = LineString(line2)
    return polygon.intersects(line2) or polygon.contains(line2)


hdmap_orgin = json.load(open("/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/waichdmap.json", "r"))["value0"]["header"]["origin"]
print(hdmap_orgin)
geojson = json.load(open("/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/test/pvbjson/waic_manual_select.geojson", "r"))
manual_seg = {feat["properties"]["id"]: feat["geometry"]["coordinates"] for feat in geojson["features"]}
tf = Transform(origin_lon=hdmap_orgin["lon"], origin_lat=hdmap_orgin["lat"], origin_height=hdmap_orgin["height"])
for key, value in manual_seg.items():
    manual_seg[key] = [tf.LLH2ENU(tf.GCJ2WGS([coord[0], coord[1], 0])) for coord in value[0]]
print(manual_seg)

segs = {}
for unisceneroot in glob.glob("/data/pvbconverter_WAIC_ALL_ORIGIN/*"):
    agent_list = os.path.join(unisceneroot, "simOpenx/agent_list.json")
    if not os.path.exists(agent_list):
        continue
    agent_list = json.load(open(agent_list, "r"))

    start = [agent_list["EgoCar"]["initialX"], agent_list["EgoCar"]["initialY"]]
    end = [agent_list["EgoCar"]["destinationX"], agent_list["EgoCar"]["destinationY"]]
    # info = json.load(open(os.path.join(unisceneroot, "pvbGt/data-tag.json"), "r"))
    info = {}
    info["name"] = unisceneroot
    info["line"] = [start, end]
    info["CN002"] = "CN-002" in open(os.path.join(unisceneroot, "pvbGt/data-tag.json"), "r").read()
    if not info["CN002"]:
        continue
    segs[unisceneroot] = [info]

mapfile = os.path.join(unisceneroot, "pilotGtParser/clip_hdmap.json")
origin = json.load(open(mapfile, "r"))["value0"]["header"]["origin"]
tf = Transform(origin["lon"], origin["lat"], origin["height"])

new_segs = {}
for key in manual_seg:
    new_segs[key] = []

for key1 in manual_seg:
    for key2 in segs:
        if key1 == key2:
            continue
        if segment_intersects_or_inside(manual_seg[key1], segs[key2][0]["line"]):
            new_segs[key1].append(deepcopy(segs[key2][0]))
for key, value in new_segs.items():
    print(key, len(value))
# new_segs.pop("2025_07_10_11_27_38_pilotGtParser")
json.dump(new_segs, open("/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/test/pvbjson/segments4.json", "w"))
# exit()

from scenextoolkit.scenequery.combiner_reconvert import uniscene_proto_combiner

# newcase_root = "/data/pvbconverter_WAIC_ALL_SEG_manual_new_cn002"
# for key in new_segs:
#     bounary = manual_seg[key]
#     bounary = [tf.ENU2LLH(coord + [0])[:2] for coord in bounary]

#     casename = os.path.basename(key)
#     newcase = os.path.join(newcase_root, casename)
#     uniscene_proto_combiner([new_segs[key][i]["name"] for i in range(len(new_segs[key]))], newcase, bounary)

# newcase_root = "/data/pvbconverter_WAIC_ALL_SEG_manual_subcase_cn002"
# unique_sub_cases = set()
# for key in new_segs:
#     for value in new_segs[key]:
#         unique_sub_cases.add(value["name"])
# print(unique_sub_cases)
# import shutil
# for case in unique_sub_cases:
#     casename = os.path.basename(case)
#     newcase = os.path.join(newcase_root, casename)
#     uniscene_proto_combiner([case], newcase)
#     shutil.copy(f"{case}/pvbGt/data-tag.json", f"{newcase}/pvbGt/data-tag.json")
