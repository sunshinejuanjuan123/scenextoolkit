S3Path=$1

bash -x $(dirname "$0")/../../scripts/docker/run_scenextoolkit.sh $S3Path

# function get_config () {
#  source /opt/conda/bin/activate py39
#  python $(dirname "$0")/../../demo/scripts/data/aoss_cli.py copy $S3Path/env_config.sh /tmp/env_config.sh 
# }

# get_config
# if [ -f "/tmp/env_config.sh" ]; then
#     source /tmp/env_config.sh
# else
#     S3Path=$S3Path
#     LocalPath=/ws/`basename $S3Path`
#     is_ue=false
# fi

# infer_test_file=`bash -x $(dirname "$0")/../../scripts/docker/run_scenextoolkit.sh $S3Path $LocalPath $is_ue`

# test bash demo/docker/run_metric.sh private_cloud:s3://e2e-metric/full_scene_test/2024_12_23_08_43_27_pilotGtParser_full
# bash demo/docker/run_report.sh