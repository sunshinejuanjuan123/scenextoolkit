from aoss_client.client import Client
from io import StringIO


class WarpedClient(Client):

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

    def get_text_file_by_s3_key(self, s3_path):
        """
        Gets a text file from S3 and returns it as a StringIO object.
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

        return s3_path
