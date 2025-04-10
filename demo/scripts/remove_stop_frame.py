import os
from matplotlib import pyplot as plt
import numpy as np
import json
from scenextoolkit.scenequery.elements import Track, ObjectState
from scenextoolkit.scenequery.slicer import uniscene_proto_slicer

root = "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor"

for casename in os.listdir(root):

    proto_filename = os.path.join(root, casename, "plannerGt/unisceneproto.json")
    try:
        data = json.load(open(proto_filename, "r"))
    except:
        import traceback
        traceback.print_exc()
        continue

    ego_track = Track.from_proto_info(data["tracks"][data["sdc_track_index"]])

    speeds = []
    for timestamp_prev, timestamp in zip(data["timestamps_seconds"][:-1], data["timestamps_seconds"][1:]):
        obj: ObjectState = ego_track.get_object_status_by_timestamp(timestamp)
        prev_obj = ego_track.get_object_status_by_timestamp(timestamp_prev)

        speed = np.linalg.norm(np.array(obj._center_pos) - np.array(prev_obj._center_pos)) / 0.1
        speeds.append(speed)

    start_idx = 0
    end_idx = len(speeds)
    for idx, speed in enumerate(speeds):
        if speed > 0.2:
            break
        start_idx = idx

    for idx, speed in enumerate(reversed(speeds)):
        if speed > 0.2:
            break
        end_idx = len(speeds) - idx
    uniscene_proto_slicer(proto_filename, slice(start_idx, end_idx))
    # plt.plot(speeds[slice(start_idx, end_idx)])
    # plt.show()
