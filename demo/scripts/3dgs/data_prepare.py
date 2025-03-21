import sys
import os
from io import BytesIO
import tempfile

from scenextoolkit.utils.aoss import WarpedClient
from read_write_model import read_images_binary

GS_ROOT = sys.argv[1]
LOCAL_ROOT = sys.argv[2]
GT_ROOT = sys.argv[3]

client = WarpedClient()

with tempfile.NamedTemporaryFile() as images_bin_file:
    client.download_file(os.path.join(GS_ROOT, "colmap/sparse_sfm/images.bin"), images_bin_file.name)
    images = read_images_binary(images_bin_file.name)

camera_id_name = {}
for image in images.values():
    if image.camera_id in camera_id_name:
        continue
    camera_id_name[image.camera_id] = image.name.split("/")[0]

ckpt_roots = []
for res in client.get_file_iterator(GS_ROOT):
    path_without_s3 = res[0]
    if "events.out.tfevents" in path_without_s3:
        ckpt_roots.append(os.path.join("private_cloud:s3://", os.path.dirname(path_without_s3)))

camera_name_ckpt = {}
for index, ckpt_root in enumerate(sorted(ckpt_roots)):
    camera_name_ckpt[camera_id_name[index+1]] = ckpt_root

print(camera_name_ckpt)

for camera_name, ckpt_root in camera_name_ckpt.items():
    print(f"{camera_name}: {ckpt_root}")
    local_camera_root = os.path.join(LOCAL_ROOT, camera_name)
    os.system(f"sads-cli sync {ckpt_root} {local_camera_root} --extra '--exclude \".mp4$\" --exclude \".jpg$\"' ")
    remote_colmap = os.path.join(GS_ROOT, "colmap/sparse_sfm_enu_" + camera_name)
    os.system(f"sads-cli sync {remote_colmap} {local_camera_root}")

local_uniscene_root = os.path.join(LOCAL_ROOT, "uniscene_root")
remote_uniscene_root = GT_ROOT

os.system(f"sads-cli sync {remote_uniscene_root} {local_uniscene_root} --extra '--exclude \".png$\" --exclude \".pcd$\" --exclude \".jpg$\"'")

cmd_template = "python '/home/SENSETIME/zhangjiahao1/Project/3dgsdev/st/street_gaussians_ns/scripts/render.py' --load-config {config} --unisceneproto {unisceneproto} --unisceneroot {unisceneroot} --camera {camera}"

for camera_name in camera_name_ckpt.keys():
    cmd = cmd_template.format(config=os.path.join(LOCAL_ROOT, camera_name, "config.yml"), 
                     unisceneproto=os.path.join(local_uniscene_root, "plannerGt/unisceneproto.json"), 
                     unisceneroot=local_uniscene_root, camera=camera_name)
    os.system(cmd)