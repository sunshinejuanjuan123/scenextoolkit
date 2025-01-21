import os
import json
from scenextoolkit.scenequery.elements import SensorFrames, Cameras

with open("/data/pvbconverter_ue/batch/GtParser_1_17/plannerGt/unisceneproto.json", "r") as f:
    data = json.load(f)

uniscene_root = "/data/pvbconverter_ue/batch/GtParser_1_17"

frames = SensorFrames.from_proto_info(data["sensor_frames"])
cams = Cameras.from_proto_info(data["cameras"])

for cam in cams.get_cameras():
    if "fov195" in cam.name:
        continue
    raw_list = sorted(os.listdir(os.path.join(uniscene_root, "pvbGt/cameras", cam.name)))[-201:-1]
    for timestamp in frames.timestamps:
        dst_name = frames.get_image_by_id_and_timestamp(cam.id, timestamp)
        os.rename(os.path.join(uniscene_root, "pvbGt/cameras", cam.name, raw_list[frames.get_frame_id_by_timestamp(timestamp)]),
                  os.path.join(uniscene_root, dst_name))
