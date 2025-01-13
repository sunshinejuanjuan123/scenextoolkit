import os
import sys

from scenextoolkit.scenemetric.tensorboard_parser import run_tb

# scene_root = sys.argv[-1]

root = "/data/pvbconverter_18/"
for scene_dir in os.listdir(root):
    if os.path.isdir(os.path.join(root, scene_dir)):
        scene_root = os.path.join(root, scene_dir)
        print(scene_root)

        # if os.path.exists(os.path.join(root, scene_dir, "metric/ouput_results")):
        #     print("exists")
        #     continue

        # detr3d
        os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -d -m \
                -s private_cloud:s3://e2e-metric/unisceneGt/ue12_20 -u""")

        os.system("""ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
                source /usr/local/lib/miniconda3/bin/activate spider; \
                sh run.sh projects/configs/infer_configs/infer_test.py'""")

        os.system(f"""scp -r spetr-docker:/root/code/detr3d_kzl/work_dirs/infer_configs/infer_test/cnop_7v/ouput_results \
                {os.path.join(scene_root, 'metric')}""")

        # 2d metric
        os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -r""")

root = "/data/pvbconverter_18_3dgs/"
for scene_dir in os.listdir(root):
    if os.path.isdir(os.path.join(root, scene_dir)):
        scene_root = os.path.join(root, scene_dir)
        print(scene_root)
        # if os.path.exists(os.path.join(root, scene_dir, "metric/ouput_results")):
        #     print("exists")
        #     continue
        # detr3d
        os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -d -m \
                -s private_cloud:s3://e2e-metric/unisceneGt/ue12_20 -u""")

        os.system("""ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
                source /usr/local/lib/miniconda3/bin/activate spider; \
                sh run.sh projects/configs/infer_configs/infer_test.py'""")

        os.system(f"""scp -r spetr-docker:/root/code/detr3d_kzl/work_dirs/infer_configs/infer_test/cnop_7v/ouput_results \
                {os.path.join(scene_root, 'metric')}""")

        # 3dgs training
        # run_tb(scene_root)

        # 2d metric
        os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -r""")
