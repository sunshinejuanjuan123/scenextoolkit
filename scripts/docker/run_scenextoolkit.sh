
S3Path=$1
LocalPath=$2
is_ue=$3

ue_2d_arg=""
if [ "$is_ue" = true ] ; then
    ue_2d_arg="--ue"
fi

source /opt/conda/bin/activate py39

python $(dirname "$0")/../../demo/scripts/data/aoss_cli.py sync $S3Path $LocalPath 

python -m scenextoolkit.scenemetric -i $LocalPath -r $ue_2d_arg

if [ "$is_ue" = true ] ; then
    python -m scenextoolkit.sceneconverter.uniscene2detr3d.ue_uniscene \
     $LocalPath $LocalPath
else
    python -m scenextoolkit.sceneconverter.uniscene2detr3d.uniscene \
     $LocalPath $LocalPath
fi


python $(dirname "$0")/../../demo/scripts/metric/docker_template.py $LocalPath

# target_infer=projects/configs/infer_configs/`basename $LocalPath`_infer_test.py
# echo $target_infer
# cp $LocalPath/infer_test.py $target_infer
