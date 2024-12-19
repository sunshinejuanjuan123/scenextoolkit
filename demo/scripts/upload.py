from scenextoolkit.utils.aoss import WarpedClient
import sys


def upload_all_by_folder(aoss_conf, local_root, remote_root, multi_thread=False):
    client = WarpedClient(aoss_conf)
    client.copy_tree_2_s3(local_root, remote_root, multi_thread=multi_thread)


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print("Usage: python upload_all_by_folder.py config_file local_root remote_root")
    else:
        aoss_conf = sys.argv[1]
        local_root = sys.argv[2]
        remote_root = sys.argv[3]
        upload_all_by_folder(aoss_conf, local_root, remote_root, True)
