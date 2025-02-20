S3Path=$1
$LocalPath=/ws/`basename $S3Path`

source /opt/conda/bin/activate py39

python $(dirname "$0")/../../demo/scripts/metric/training_result_parser.py \
 $LocalPath/metric/ouput_results

# parse detr3d
python $(dirname "$0")/../../demo/scripts/metric/training_result_parser.py \
 $LocalPath/metric/ouput_results/ouput_results

# report
python -m scenextoolkit.scenemetric.report $LocalPath


python $(dirname "$0")/../../demo/scripts/data/aoss_cli.py sync $LocalPath $S3Path

if [ $LocalPath != "" ]; then
 rm -rf $LocalPath
fi