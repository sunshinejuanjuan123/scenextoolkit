import sys
import os
import tempfile

from scenextoolkit.config.common import CommonSettings


KEY_STRING = "%PLACEHOLDER%"


def generate_infer_script(uniscene_root):
    """Generate the template file for inference"""

    srcfile = os.path.join(CommonSettings.scenextoolkit_root, "test/data/infer_test_template.txt")
    dstfile = tempfile.mkstemp(suffix=".py", prefix="infer_test_")[1]

    if uniscene_root.endswith("/"):
        uniscene_root = uniscene_root[:-1]

    target_s3 = "private_cloud:s3://e2e-metric/metric_test/{}/".format(os.path.basename(uniscene_root))
    if target_s3.endswith("/"):
        target_s3 = target_s3[:-1]

    with open(srcfile, "r") as f:
        content = f.read()
        content = content.replace(KEY_STRING, target_s3)

    with open(dstfile, "w") as f:
        f.write(content)

    return dstfile, target_s3


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python generate_infer_script.py [UNISCENE ROOT]")
        sys.exit()

    uni_root = sys.argv[-1]

    dstfile, target_s3 = generate_infer_script(uni_root)

    os.system(f"""python -m scenextoolkit.scenemetric -i {uni_root} -d -m \
            -s {target_s3} -u""")

    os.system(f"""scp {dstfile} spetr-docker:/root/code/detr3d_kzl/projects/configs/infer_configs/infer_test.py""")

    os.system("""ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
            source /usr/local/lib/miniconda3/bin/activate spider; \
            sh run.sh projects/configs/infer_configs/infer_test.py'""")

    os.system(f"""scp -r spetr-docker:/root/code/detr3d_kzl/work_dirs/infer_configs/infer_test/cnop_7v/ouput_results \
            {os.path.join(uni_root, 'metric')}""")

    os.remove(dstfile)
