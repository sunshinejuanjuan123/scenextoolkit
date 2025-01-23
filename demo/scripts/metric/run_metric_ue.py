import os
import sys

from scenextoolkit.scenemetric.tensorboard_parser import run_tb

# scene_root = sys.argv[-1]

if len(sys.argv) == 2:
    root = sys.argv[1]
else:
    root = "/data/pvbconverter_ue/batch"

for scene_dir in os.listdir(root):
    if os.path.isdir(os.path.join(root, scene_dir)):
        scene_root = os.path.join(root, scene_dir)
        print(scene_root)
        # detr3d
        os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -u -m -d --ue""")

        # metric2d
        os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -r --ue""")
