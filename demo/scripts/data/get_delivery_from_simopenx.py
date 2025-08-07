import os
import json
import glob
import json

from copy import deepcopy

from mapxtoolkit.utils.transform import Transform

from shapely.geometry import LineString


def segment_intersects_or_inside(line1, line2):
    line1 = LineString(line1)
    line2 = LineString(line2)
    polygon = line1.buffer(100)
    return polygon.intersects(line2) or polygon.contains(line2)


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
    if info["CN002"]:
        continue
    segs[unisceneroot] = [info]

mapfile = os.path.join(unisceneroot, "pilotGtParser/clip_hdmap.json")
origin = json.load(open(mapfile, "r"))["value0"]["header"]["origin"]
tf = Transform(origin["lon"], origin["lat"], origin["height"])

for key1 in segs:
    for key2 in segs:
        if key1 == key2:
            continue
        if segment_intersects_or_inside(segs[key1][0]["line"], segs[key2][0]["line"]) and (segs[key1][0]["CN002"] == segs[key2][0]["CN002"]):
            segs[key1].append(segs[key2][0])

# json.dump(segs, open("/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/test/pvbjson/segments2.json", "w"))
# exit()

from scenextoolkit.scenequery.combiner_reconvert import uniscene_proto_combiner

newcase_root = "/data/pvbconverter_WAIC_ALL_SEG_100m"
for key in segs:
    line = segs[key][0]["line"]
    bounary = LineString(line).buffer(100).exterior.coords
    bounary = [tf.ENU2LLH(coord + (0,))[:2] for coord in bounary]

    casename = os.path.basename(segs[key][0]["name"])
    newcase = os.path.join(newcase_root, casename)
    uniscene_proto_combiner([segs[key][i]["name"] for i in range(len(segs[key]))], newcase, bounary)
