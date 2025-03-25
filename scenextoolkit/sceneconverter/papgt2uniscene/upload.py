import os
from scenextoolkit.utils.aoss import WarpedClient


def upload_all_by_folder(aoss_conf, local_root, remote_root, multi_thread=False):
    client = WarpedClient(aoss_conf)
    for folder in os.listdir(local_root):
        local_path = os.path.join(local_root, folder)
        remote_path = os.path.join(remote_root, folder)
        if not os.path.isdir(local_path) or "failure" in folder:
            continue
        client.copy_tree_2_s3(local_path, remote_path, multi_thread=multi_thread)
