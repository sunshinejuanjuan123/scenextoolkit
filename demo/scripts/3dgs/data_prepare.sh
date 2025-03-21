source /home/SENSETIME/zhangjiahao1/miniconda3/bin/activate street-gaussians-ns
source /mnt/hdd1/render/deproxy.sh

GS_PATH=private_cloud:s3://scenex-data-3dgs/GS/ZHIJI_200_3_1v/2025_01_10_09_49_36_pilotGtParser
GT_PATH=private_cloud:s3://scenex-data-3dgs/GT/ZHIJI_200_3/2025_01_10_09_49_36_pilotGtParser
SAVE_PATH=/mnt/hdd1/render/pvb_200

python data_prepare.py $GS_PATH $SAVE_PATH $GT_PATH