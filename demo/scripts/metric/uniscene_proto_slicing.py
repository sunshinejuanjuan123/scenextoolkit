#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/01/24 15:30:14
@Desc:

'''


import os
import json
import copy

# for uniscene proto version uniscene_e2e_1224.proto


def uniscene_proto_slicer(input_file, slice_index=slice(0, 200)):

    with open(input_file, 'r') as f:
        data = json.load(f)

    data["timestamps_seconds"] = data["timestamps_seconds"][slice_index]
    data["sensor_frames"] = data["sensor_frames"][slice_index]
    data["ego_status"] = data["ego_status"][slice_index]

    timestamps = data["timestamps_seconds"]
    track_to_remove = []
    for track_id, track in enumerate(data["tracks"]):
        track2 = copy.deepcopy(track)
        track2["object_states"] = []
        for state in track["object_states"]:
            if state['timestamp'] in timestamps:
                track2["object_states"].append(state)
        if not len(track2["object_states"]):
            track_to_remove.append(track_id)
            print("Removed track {}".format(track_id))
            continue
        data["tracks"][track_id] = track2
    for track_id in reversed(track_to_remove):
        del data["tracks"][track_id]
    # output_file = os.path.splitext(input_file)[0] + "_sliced.json"
    output_file = os.path.splitext(input_file)[0] + ".json"
    with open(output_file, 'w') as f:
        json.dump(data, f)


if __name__ == '__main__':
    uniscene_proto_slicer('/data/pvbconverter_wm/2024_07_05_14_59_49_pilotGtParser/plannerGt/unisceneproto.json')
