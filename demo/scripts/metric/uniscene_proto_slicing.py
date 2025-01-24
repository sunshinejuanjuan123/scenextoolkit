import os
import json
import copy


def uniscene_proto_slicer(input_file, slice_index=slice(0, 200)):

    with open(input_file, 'r') as f:
        data = json.load(f)

    data["timestamps_seconds"] = data["timestamps_seconds"][slice_index]
    data["sensor_frames"] = data["sensor_frames"][slice_index]
    data["ego_status"] = data["ego_status"][slice_index]

    timestamps = data["timestamps_seconds"]
    for track_id, track in enumerate(data["tracks"]):
        track2 = copy.deepcopy(track)
        track2["object_states"] = []
        for state in track["object_states"]:
            if state['timestamp'] in timestamps:
                track2["object_states"].append(state)
        if not len(track2["object_states"]):
            data["tracks"].pop(track_id)
            print("Removed track {}".format(track_id))
            continue
        data["tracks"][track_id] = track2
    # output_file = os.path.splitext(input_file)[0] + "_sliced.json"
    output_file = os.path.splitext(input_file)[0] + ".json"
    with open(output_file, 'w') as f:
        json.dump(data, f)


if __name__ == '__main__':
    uniscene_proto_slicer('/data/pvbconverter_wm/2024_07_05_14_59_49_pilotGtParser/plannerGt/unisceneproto.json')
