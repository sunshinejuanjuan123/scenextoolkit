import os
import sys

scene_root = sys.argv[-1]

os.system(f"""python -m scenextoolkit.scenemetric -i {scene_root} -d -m \
          -s private_cloud:s3://e2e-metric/unisceneGt/ue12_20 -u""")

os.system("""ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
          source /usr/local/lib/miniconda3/bin/activate spider; \
          sh run.sh projects/configs/infer_configs/infer_test.py'""")

os.system(f"""scp -r spetr-docker:/root/code/detr3d_kzl/work_dirs/infer_configs/infer_test/cnop_7v/ouput_results \
          {os.path.join(scene_root, 'metric')}""")
