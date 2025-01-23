import os

from scenextoolkit.config.common import CommonSettings

KEY_STRING = "%PLACEHOLDER%"


def generate_infer_script(uniscene_root: str):
    """Generate the template file for inference"""

    srcfile = "/root/code/detr3d_kzl/scenextoolkitsdk/test/data/infer_test_template_local.txt"
    dstfile = os.path.join(uniscene_root, "infer_test.py")

    if uniscene_root.endswith("/"):
        uniscene_root = uniscene_root[:-1]

    target_s3 = uniscene_root

    with open(srcfile, "r") as f:
        content = f.read()
        content = content.replace(KEY_STRING, target_s3)

    with open(dstfile, "w") as f:
        f.write(content)

    return dstfile, target_s3


if __name__ == "__main__":
    import sys
    generate_infer_script(sys.argv[1])
