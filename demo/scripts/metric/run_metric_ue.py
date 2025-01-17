import os
import sys

from scenextoolkit.scenemetric.tensorboard_parser import run_tb

# scene_root = sys.argv[-1]

root = "/data/pvbconverter_ue/batch"
for scene_dir in os.listdir(root):
    if os.path.isdir(os.path.join(root, scene_dir)):
        scene_root = os.path.join(root, scene_dir)
        print(scene_root)
        # detr3d
        os.system(f"""python scenextoolkit/sceneconverter/uniscene2detr3d/ue_uniscene.py {scene_root} \
                        private_cloud:s3://e2e-metric/unisceneGt/ue12_20""")

        os.system(f"""python demo/scripts/upload.py test/data/aoss.conf \
                        {scene_root} \
                        private_cloud:s3://e2e-metric/unisceneGt/ue12_20""")

        # 上传

        os.system("""ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
                        source /usr/local/lib/miniconda3/bin/activate spider; \
                        sh run.sh projects/configs/infer_configs/infer_test.py'""")

        os.system(f"""scp -r spetr-docker:/root/code/detr3d_kzl/work_dirs/infer_configs/infer_test/cnop_7v/ouput_results \
                        {os.path.join(scene_root, 'metric')}""")

        os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -r""")
