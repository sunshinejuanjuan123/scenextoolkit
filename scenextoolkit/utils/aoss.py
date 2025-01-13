from aoss_client.client import Client
from io import StringIO
import os
import multiprocessing as mp
from tqdm import tqdm


class WarpedClient(Client):

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

    def get_text_file_by_s3_key(self, s3_path):
        """
        Gets a text file from S3 and returns it as a StringIO object in memory.
        for csv and jsonlines usage
        """
        return StringIO(self.get(s3_path).decode('utf-8'))

    def fix_prefix(self, s3_path, prefix=None):
        """
        Use ad_system_common as the default prefix for S3 paths
        if not already specified.
        """

        if prefix is None:
            prefix = "ad_system_common:"
        else:
            prefix = prefix.strip(":") + ":"

        if prefix not in s3_path and s3_path[:2] == "s3":
            s3_path = prefix + s3_path
        elif "s3:" in s3_path:
            s3_path = s3_path.replace(s3_path.split(":")[0] + ":", prefix)

        s3_path = s3_path.replace("{", "").replace("}", "")

        return s3_path

    def copy_tree_2_local(self, src_path, dst_path):
        """
        Copies a tree from S3 to the local file system.
        """
        cluster = src_path.split(":")[0]

        # Remove trailing slashes
        if src_path.endswith("/"):
            src_path = src_path[:-1]

        for k, v in self.get_file_iterator(src_path):
            s3_file_path = "{}:s3://{}".format(cluster, k)
            local_path = s3_file_path.split(src_path)[1][1:]
            os.makedirs(os.path.dirname(os.path.join(dst_path, local_path)), exist_ok=True)
            self.download_file(s3_file_path, os.path.join(dst_path, local_path))

    def copy_tree_2_s3(self, src_path, dst_path, multi_thread=False):
        """
        Copies a tree from the local file system to S3.
        """
        if not multi_thread:
            for root, dirs, files in os.walk(src_path):
                for f in files:
                    relpath = os.path.relpath(root, src_path)
                    if relpath == ".":
                        s3_file_path = os.path.join(dst_path, f)
                    else:
                        s3_file_path = os.path.join(dst_path, relpath, f)
                    self.upload_file(s3_file_path, os.path.join(root, f))
        else:
            args = []
            pool = mp.Pool(16)
            for root, dirs, files in os.walk(src_path):
                for f in files:
                    relpath = os.path.relpath(root, src_path)
                    if relpath == ".":
                        s3_file_path = os.path.join(dst_path, f)
                    else:
                        s3_file_path = os.path.join(dst_path, relpath, f)
                    args.append((s3_file_path, os.path.join(root, f)))

            pool.starmap(self.upload_file, tqdm(args, total=len(args), desc="Uploading files to S3"))

    def download_first_object(self, src_path, dst_path):
        """
        Downloads the first object in an S3 tree and returns it as a StringIO object.
        """
        cluster = src_path.split(":")[0]
        for k, v in self.get_file_iterator(src_path):
            s3_file_path = "{}:s3://{}".format(cluster, k)
            local_path = s3_file_path.split(src_path)[1][1:]
            os.makedirs(os.path.dirname(os.path.join(dst_path, local_path)), exist_ok=True)
            self.download_file(s3_file_path, os.path.join(dst_path, local_path))
            break
