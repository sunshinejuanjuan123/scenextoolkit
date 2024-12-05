from aoss_client.client import Client
from io import StringIO
import os


class WarpedClient(Client):

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

    def get_text_file_by_s3_key(self, s3_path):
        """
        Gets a text file from S3 and returns it as a StringIO object in memory.
        for csv and jsonlines usage
        """
        return StringIO(self.get(s3_path).decode('utf-8'))

    def fix_prefix(self, s3_path):
        """
        Use ad_system_common as the default prefix for S3 paths
        if not already specified.
        """
        if "ad_system_common" not in s3_path:
            s3_path = 'ad_system_common:' + s3_path
        elif "ad_system_common_auto" in s3_path:
            s3_path = s3_path.replace("ad_system_common_auto", "ad_system_common")
        else:
            pass

        s3_path = s3_path.replace("{", "").replace("}", "")

        return s3_path

    def copy_tree_2_local(self, src_path, dst_path):
        """
        Copies a tree from S3 to the local file system.
        """
        cluster = src_path.split(":")[0]
        for k, v in self.get_file_iterator(src_path):
            s3_file_path = "{}:s3://{}".format(cluster, k)
            local_path = s3_file_path.split(src_path)[1][1:]
            os.makedirs(os.path.dirname(os.path.join(dst_path, local_path)), exist_ok=True)
            self.download_file(s3_file_path, os.path.join(dst_path, local_path))
