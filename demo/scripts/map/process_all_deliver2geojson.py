import os
import sys

argv = sys.argv

input = argv[1]
output = argv[2]

for jsonl_file in os.listdir(input):
    cmd = """python demo/scripts/map/get_geojson_from_deliver.py {} {}""".format(
        os.path.join(input, jsonl_file), os.path.join(output, jsonl_file.replace(".jsonl", ".geojson")))

    print(cmd)
    os.system(cmd)
