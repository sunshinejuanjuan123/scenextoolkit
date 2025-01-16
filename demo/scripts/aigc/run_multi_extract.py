import os
import sys

if len(sys.argv) > 1:
    uniscenes_root = sys.argv[1]
else:
    raise ValueError("Please provide the path to the uniscenes dataset as first argument")

for uniscnene in os.listdir(uniscenes_root):
    uniscene_path = os.path.join(uniscenes_root, uniscnene)
    os.system("python3 demo/scripts/aigc/gt_vehicle_extractor.py {}".format(uniscene_path))
