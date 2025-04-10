from aoss_client.client import Client
from io import StringIO
import os
import multiprocessing as mp
from tqdm import tqdm
from functools import cached_property
import configparser

from scenextoolkit.config.common import CommonSettings


class WarpedClient(Client):

    def __init__(self, *args, **kwargs):

        if len(args) == 0:
            args = (CommonSettings.aoss_conf, )

        super().__init__(*args, **kwargs)

    @cached_property
    def config(self):
        """
        Parses the AOSS config file and returns it as a ConfigParser object.
        """
        config = configparser.ConfigParser()
        config.read([CommonSettings.aoss_conf])
        return config

    def get_text_file_by_s3_key(self, s3_path):
        """
        Gets a text file from S3 and returns it as a StringIO object in memory.
        for csv and jsonlines usage
        """
        return StringIO(self.get(s3_path).decode('utf-8'))

    def fix_prefix(self, s3_path: str, prefix=None):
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
        s3_path = s3_path.rstrip("/")

        return s3_path

    def copy_tree_2_local(self, src_path, dst_path, include=[], exclude=[]):
        """
        Copies a tree from S3 to the local file system.
        """
        self.aws_sync(src_path, dst_path, include=include, exclude=exclude)
        return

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
        self.aws_sync(src_path, dst_path)
        return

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

    def download_first_object(self, src_path, dst_path, filter=[".jpg", ".png"]):
        """
        Downloads the first object in an S3 tree and returns it as a StringIO object.
        """
        cluster = src_path.split(":")[0]
        for k, v in self.get_file_iterator(src_path):
            s3_file_path = "{}:s3://{}".format(cluster, k)
            if not any(s3_file_path.endswith(f) for f in filter):
                continue
            local_path = s3_file_path.split(src_path)[1][1:]
            os.makedirs(os.path.dirname(os.path.join(dst_path, local_path)), exist_ok=True)
            self.download_file(s3_file_path, os.path.join(dst_path, local_path))
            break

    def aws_sync(self, src_path, dst_path, include=[], exclude=[]):
        """
        Sync a tree between S3 and local file system using the aws cli.
        """
        if "s3:" in src_path:
            cluster = src_path.split(":")[0]
            src_path = src_path.replace(cluster + ":", "")
        else:
            cluster = dst_path.split(":")[0]
            dst_path = dst_path.replace(cluster + ":", "")
        prefix_cmd = self.parse_aws_config(cluster)

        if include == [] and exclude == []:
            extra_cmd = ""
        else:
            extra_cmd = "--exclude \'*\' "

        for i in include:
            extra_cmd += "--include \'{}\' ".format(i)
        for e in exclude:
            extra_cmd += "--exclude \'{}\' ".format(e)

        cmd = prefix_cmd + " s3 sync {0} {1} {2}".format(src_path, dst_path, extra_cmd)
        os.system(cmd)

    def aws_copy(self, src_path, dst_path, recursive=False):
        """
        Copy a tree between S3 and local file system using the aws cli.
        """
        if "s3:" in src_path:
            cluster = src_path.split(":")[0]
            src_path = src_path.replace(cluster + ":", "")
        else:
            cluster = dst_path.split(":")[0]
            dst_path = dst_path.replace(cluster + ":", "")
        prefix_cmd = self.parse_aws_config(cluster)
        if recursive:
            recursive_cmd = "--recursive"
        else:
            recursive_cmd = ""
        cmd = prefix_cmd + " s3 cp {0} {1} {2}".format(recursive_cmd, src_path, dst_path)
        os.system(cmd)

    def aws_remove(self, src_path, recursive=False):
        """
        Remove a S3 remote tree using the aws cli.
        """
        if "s3:" in src_path:
            cluster = src_path.split(":")[0]
            src_path = src_path.replace(cluster + ":", "")
        prefix_cmd = self.parse_aws_config(cluster)
        if recursive:
            recursive_cmd = "--recursive"
        else:
            recursive_cmd = ""
        cmd = prefix_cmd + " s3 rm {0} {1}".format(recursive_cmd, src_path)
        os.system(cmd)

    def parse_aws_config(self, cluster):
        """
        Parse aws credentials from config file
        """
        # if cluster in self.config:
        #     print("cluster found")
        # else:
        #     print("cluster not found")
        if not cluster in self.config:
            raise ValueError("Cluster not found in AOSS config file.")
        access_key = self.config[cluster]["access_key"]
        secret_key = self.config[cluster]["secret_key"]
        host_base = self.config[cluster]["host_base"]

        cmd = "AWS_ACCESS_KEY_ID={0} AWS_SECRET_ACCESS_KEY={1} python -m awscli --only-show-errors --endpoint-url {2} "

        return cmd.format(access_key, secret_key, host_base)

    def get_ads_addr(self, src_path):
        if "s3:" in src_path:
            cluster = src_path.split(":")[0]
            src_path = src_path.replace(cluster + ":", "")
            bucket = src_path.split("/")[2]
            relative = src_path.split(bucket + "/")[1]

            access_key = self.config[cluster]["access_key"]
            secret_key = self.config[cluster]["secret_key"]
            host_base = self.config[cluster]["host_base"].split("http://")[1]

            ads_addr = "s3://{ak}:{sk}@{bucket}.{host}/{relative}"

            return ads_addr.format(ak=access_key, sk=secret_key, host=host_base, bucket=bucket, relative=relative)
        else:
            return src_path


if __name__ == "__main__":
    """
    Testing code
    """
    client = WarpedClient()
    client.aws_sync("private_cloud:s3://e2e-metric/full_scene/GtParser_1_22_A02-548", "/tmp/GtParser_1_22_A02-548")
