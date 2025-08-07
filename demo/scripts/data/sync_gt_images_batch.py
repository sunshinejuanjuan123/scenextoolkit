import os
import glob

for unisceneroot in glob.glob("/data/pvbconverter_WAIC_ALL_SEGv4_subcases/*"):
    os.system(f"python /home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/demo/scripts/data/sync_gt_images.py {unisceneroot}")
