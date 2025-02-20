S3Path=$1

function get_config () {
 source /opt/conda/bin/activate py39
 python demo/scripts/data/aoss_cli.py copy $S3Path/env_config.sh /tmp/env_config.sh 
}

get_config
source /tmp/env_config.sh

infer_test_file=`bash -x demo/docker/run_scenextoolkit.sh $S3Path $LocalPath $is_ue`

# source /opt/conda/bin/activate py39
# python demo/scripts/data/aoss_cli.py sync $LocalPath $S3Path

# if [ $LocalPath != "" ]; then
#  rm -rf $LocalPath
# fi

# test bash demo/docker/run_metric.sh private_cloud:s3://e2e-metric/full_scene_test/2024_12_23_08_43_27_pilotGtParser_full
# bash demo/docker/run_report.sh