import os


def run_one_case(uniscene_root, s3_prefix="private_cloud:s3://e2e-metric/full_scene"):

    scene_name = os.path.basename(uniscene_root)
    s3_with_cluster = os.path.join(s3_prefix, scene_name)
    s3_without_cluster = ":".join(s3_with_cluster.split(":")[1:])

    upload_cmd = "python3 demo/scripts/upload.py test/data/aoss.conf {0} {1}".format(uniscene_root, s3_with_cluster)

    run_cmd = """ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
                now=$(date +"%Y%m%d_%H%M%S"); bash -x run_metric_all.sh \
                {0} /root/code/detr3d_kzl/work_dirs/uniscene/{1} false \
                2>&1|tee scenextoolkit_logs/eval-$now.log'""".format(s3_without_cluster, scene_name)

    reupload_cmd = """ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
                    source /usr/local/lib/miniconda3/bin/activate s3; \
                    python -m awscli s3 sync /root/code/detr3d_kzl/work_dirs/uniscene/{0} \
                    {1} --profile private \
                    --endpoint-url=http://aoss-business-v2.st-sh-01.sensecoreapi-oss.cn;'""".format(scene_name, s3_without_cluster)

    os.system(upload_cmd)
    os.system(run_cmd)
    os.system(reupload_cmd)


if __name__ == "__main__":
    # import argparse
    # parser = argparse.ArgumentParser()
    # parser.add_argument('-u', '--uniscene-root', type=str)
    # args = parser.parse_args()
    # run_one_case(args.uniscene_root)

    uniscenes_root = "/data/pvbconverter_wm"
    for case in os.listdir(uniscenes_root):
        print("===============")
        print(case)
        print("===============")
        run_one_case(os.path.join(uniscenes_root, case))
