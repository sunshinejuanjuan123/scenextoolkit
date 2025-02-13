import os
import sys
import multiprocessing
import numpy as np

folder_path = sys.argv[1]

cmds = []

for dir in os.listdir(folder_path):
    scene = os.path.join(folder_path, dir)
    if not os.path.isdir(scene):
        continue

    print("Processing {}".format(scene))

    uniscene_origin = os.path.join(scene, "plannerGt/unisceneproto.json")
    uniscene_shifted_template = os.path.join(scene, "plannerGt/unisceneproto_shifted_{0}.json")

    cmd_template = """python 'demo/scripts/proto/ego_shift.py' -u {0} -o {1} -p 0,{2},0"""

    for i in np.linspace(-5, 5, 21):
        if i == 0:
            continue
        if i < 0:
            postfix = "right_{}".format(-i)
        else:
            postfix = "left_{}".format(i)

        cmd = cmd_template.format(uniscene_origin, uniscene_shifted_template.format(postfix), i)
        cmds.append(cmd)

pool = multiprocessing.Pool(processes=16)
results = pool.map(os.system, cmds)
