import os
import sys

import numpy as np

folder_path = sys.argv[1]

for dir in os.listdir(folder_path):
    scene = os.path.join(folder_path, dir)
    if not os.path.isdir(scene):
        continue

    uniscene_origin = os.path.join(scene, "plannerGt/unisceneproto.json")
    uniscene_shifted_template = os.path.join(scene, "plannerGt/unisceneproto_shifted_{}.json")

    cmd_template = """python 'demo/scripts/proto/ego_shift.py' -u {} -o {} -p 0,{},0"""

    for i in np.linspace(-5, 5, 11):
        if i == 0:
            continue
        if i < 0:
            postfix = "left_{}".format(i)
        else:
            postfix = "right_{}".format(i)

        os.system(cmd_template.format(uniscene_origin, uniscene_shifted_template.format(postfix), i))
