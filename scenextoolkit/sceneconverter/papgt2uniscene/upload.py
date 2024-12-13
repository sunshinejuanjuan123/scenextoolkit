from scenextoolkit.utils.aoss import WarpedClient


def upload_all_by_folder(aoss_conf, local_root, remote_root, multi_thread=False):
    client = WarpedClient(aoss_conf)
    client.copy_tree_2_s3(local_root, remote_root, multi_thread=multi_thread)
