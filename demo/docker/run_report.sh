S3Path=$1

function get_config () {
 source /opt/conda/bin/activate py39
 python demo/scripts/data/aoss_cli.py copy $S3Path/env_config.sh /tmp/env_config.sh 
}

get_config
source /tmp/env_config.sh

source /opt/conda/bin/activate py39

python demo/scripts/metric/training_result_parser.py \
 $LocalPath/metric/ouput_results

# parse detr3d
python demo/scripts/metric/training_result_parser.py \
 $LocalPath/metric/ouput_results/ouput_results

# report
python -m scenextoolkit.scenemetric.report $LocalPath


python demo/scripts/data/aoss_cli.py sync $LocalPath $S3Path

if [ $LocalPath != "" ]; then
 rm -rf $LocalPath
fi