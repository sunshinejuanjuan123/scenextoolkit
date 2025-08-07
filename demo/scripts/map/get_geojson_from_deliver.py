import os
import sys
import tempfile
import json
from copy import deepcopy
import pandas as pd
import multiprocessing as mp
import tqdm

from scenextoolkit.config.common import CommonSettings
from scenextoolkit.utils.aoss import WarpedClient
from scenextoolkit.utils.file import load_dict_data
from scenextoolkit.sceneconverter.papgt2uniscene.convert import parser_ego_state_fro_csv

from mapxtoolkit.utils.transform import Transform

src_jsonl = sys.argv[1]
dst_geojson = sys.argv[2]

client = WarpedClient(CommonSettings.aoss_conf)
default_feature = {
    'type': 'Feature',
    'geometry': {
        'type': 'LineString',
        'coordinates': []
    },
    'properties': {
        "name": "default"
    },
}

clips = load_dict_data(src_jsonl)
if isinstance(clips[0], str):
    # new format patch
    new_delivery = []
    for s3_sub_delivery in clips:
        new_delivery.extend(json.loads(client.get(client.fix_prefix(s3_sub_delivery))))
    clips = new_delivery


def single_clip_process(item: dict) -> dict:

    try:

        # datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(
        #     item["meta_json"].replace("meta.json", "data-tag.json"))))

        # parser_s3Path = client.fix_prefix(datatag_json["father_data_link"])
        # parser_name = parser_s3Path.split("/")[-1]
        tf = Transform()
        datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(
            item["meta_json"])))

        parser_s3Path = client.fix_prefix(datatag_json["data_parsed"])
        parser_name = parser_s3Path.split("/")[-1]

        if client.contains(os.path.join(parser_s3Path, "ved", "bynav_inspva.csv")):
            csv_iofile = client.get_text_file_by_s3_key(os.path.join(parser_s3Path, "ved", "bynav_inspva.csv"))
        else:
            csv_iofile = client.get_text_file_by_s3_key(os.path.join(parser_s3Path, "ved", "nav_inspva.csv"))

        csv_data = pd.read_csv(csv_iofile)
        ego_state = parser_ego_state_fro_csv(csv_data, False)

        feature = deepcopy(default_feature)
        feature['properties']['name'] = parser_name
        feature['properties']['data-tag'] = json.dumps(item)

        if ego_state[sorted(ego_state.keys())[0]]["llh"][0] < 10 or ego_state[sorted(ego_state.keys())[0]]["llh"][1] < 10:
            raise ValueError("The ego vehicle is not in China")

        for timestamp in sorted(ego_state.keys())[::100]:
            feature['geometry']['coordinates'].append(tf.WGS2GCJ(ego_state[timestamp]["llh"]))

        return feature

    except Exception as e:

        print(e)
        return None


pool = mp.Pool(16)
features = []
for feature in tqdm.tqdm(pool.imap_unordered(single_clip_process, clips),
                         total=len(clips),
                         desc='Processing files'):
    if feature is not None:
        features.append(feature)

    pool.close()

geojson = {'type': 'FeatureCollection', 'features': features}

with open(dst_geojson, 'w') as f:
    json.dump(geojson, f)
