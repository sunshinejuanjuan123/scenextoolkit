import os
import json
import shutil

cases_root = "/home/mnt/zhangjiahao1/3dgs/st/pvb_18_scene"
dst_root = "/home/mnt/zhangjiahao1/uniscene_data/pvb182"

for f in os.listdir(cases_root):
    case_root = os.path.join(cases_root, f)
    if os.path.isdir(case_root):
        founded = False
        for root, dirs, files in os.walk(case_root):
            for name in files:
                if "events.out" in name:
                    founded = True
                    break
            if founded:
                break
        # copy tensorboard
        if not os.path.exists(os.path.join(root, "renders/all/rgb")):
            continue
        if os.path.exists(os.path.join(dst_root, f)):
            continue
        os.makedirs(os.path.join(dst_root, f), exist_ok=True)
        shutil.copyfile(os.path.join(root, name), os.path.join(dst_root, f, "events.out"))s
        shutil.copyfile(os.path.join(root, "config.yml"), os.path.join(dst_root, f, "config.yml"))
        shutil.copytree(os.path.join(root, "renders/all/rgb"), os.path.join(dst_root, f, "rgb"))
