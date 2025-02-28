import os
import json
import copy
import time


def uniscene_proto_slicer(input_file, slice_index=slice(0, 200)):

    with open(input_file, 'r') as f:
        data = json.load(f)

    if (slice_index.stop is None or slice_index.stop >= len(data["timestamps_seconds"])) and slice_index.start == 0:
        print("No slicing needed")
        return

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
    os.rename(input_file, input_file + ".{}.bak".format(time.strftime("%Y%m%d_%H%M%S")))
    output_file = os.path.splitext(input_file)[0] + ".json"
    with open(output_file, 'w') as f:
        json.dump(data, f)


if __name__ == '__main__':
    import sys
    if len(sys.argv) < 3:
        print("Usage: {} input_file [slice_index]".format(sys.argv[0]))
        exit()
    else:
        uniscene_proto_slicer(sys.argv[1], slice(int(sys.argv[2]), None if len(sys.argv) < 4 else int(sys.argv[3])))
