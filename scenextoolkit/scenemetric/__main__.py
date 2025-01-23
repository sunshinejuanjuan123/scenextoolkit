#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/01/08 16:14:10
@Desc:

'''

import os
from scenextoolkit.utils.aoss import WarpedClient
from scenextoolkit.config.common import CommonSettings
from scenextoolkit.utils.exception import exception_handler


@exception_handler
def run_detr3d_parse(args):
    """
    Parse uniscene to detr3d to get metric.
    """

    is_ue = args.ue

    # 0 初始化
    from scenextoolkit.scenemetric.detr3d_result_parser import parse_detr3d_result, generate_infer_script
    infer_file, target_s3 = generate_infer_script(args.input)
    args.s3_path = target_s3
    casename = os.path.basename(args.input)

    # 1 转换
    if not is_ue:
        from scenextoolkit.sceneconverter.uniscene2detr3d.uniscene import prepare_single_case_training_data
    else:
        from scenextoolkit.sceneconverter.uniscene2detr3d.ue_uniscene import prepare_single_case_training_data
    print(args.input, args.s3_path)
    prepare_single_case_training_data(args.input, args.s3_path)

    # 2 上传
    if args.upload:
        sub_folders = ["pvbGt/cameras", "pvbTrain"]
        client = WarpedClient(args.aoss_config)
        for sub_folder in sub_folders:
            client.copy_tree_2_s3(os.path.join(args.input, sub_folder),
                                  os.path.join(args.s3_path, sub_folder), args.multi_thread)

    os.system(f"""scp {infer_file} spetr-docker:/root/code/detr3d_kzl/projects/configs/infer_configs/infer_test_{casename}.py""")
    os.remove(infer_file)

    # 3 执行
    os.system(f"""ssh spetr-docker bash -c '; cd /root/code/detr3d_kzl; \
            source /usr/local/lib/miniconda3/bin/activate spider; \
            sh run.sh projects/configs/infer_configs/infer_test_{casename}.py'""")

    # 4 下载
    detr3d_out_dir = os.path.join(args.input, 'metric', 'ouput_results')
    os.makedirs(detr3d_out_dir, exist_ok=True)
    os.system(f"""scp spetr-docker:/root/code/detr3d_kzl/work_dirs/infer_configs/infer_test_{casename}/cnop_7v/ouput_results/* \
            {detr3d_out_dir}""")

    # 5 解析
    parse_detr3d_result(args.input)


@exception_handler
def run_tb_parse(args):
    """
    Parse tensorboard log to get metric.
    """
    from scenextoolkit.scenemetric.tensorboard_parser import tabulate_events as tb_parser
    tb_parser(args.parse_tensorboard, os.path.join(args.input, 'metric', 'tensorboard.csv'))


@exception_handler
def run_yolo(args):
    """
    Run yolo metric.
    """
    is_ue = args.ue

    from scenextoolkit.scenemetric.predict import Evaluator2D
    from scenextoolkit.scenemetric.post import batch_create_grid_image, create_video_from_images
    uniscene_root = args.input

    YOLO_MODEL = './test/model/yolo11m.pt'
    result_folder = os.path.join(args.input, "metric/camera2D")

    Evaluator2D(args.input, result_folder, YOLO_MODEL, is_ue).run()
    save_folder = os.path.join(uniscene_root, "metric/camera2D-combine")
    save_video = save_folder + '.mp4'

    # 合并7V图片
    batch_create_grid_image(result_folder, save_folder)

    # 转换视频
    create_video_from_images(save_folder, save_video)


@exception_handler
def predict_batch_images():

    import argparse

    parser = argparse.ArgumentParser(description='Metric for Uniscenes')
    parser.add_argument('--input', '-i', type=str, default='./', help='Path to case folder')
    parser.add_argument('--aoss-config', '-a', type=str, default=CommonSettings.aoss_conf, help='Path to aoss config file (in .conf)')
    parser.add_argument('--multi-thread', '-m', action='store_true', help='Whether to use multi thread')
    parser.add_argument('--s3-path', '-s', type=str, default='', help='Upload converted uniscene to aoss')
    parser.add_argument('--upload', '-u', action='store_true', help='Upload converted uniscene to aoss')
    parser.add_argument('--parse-detr3d', '-d', action='store_true', help='Parse uniscene to detr3d to get metric')
    parser.add_argument('--parse-tensorboard', '-t', type=str, default='', help='Parse tensorboard to get metric')
    parser.add_argument('--run-yolo-metric', '-r', action='store_true', help='Run yolo metric')
    parser.add_argument('--ue', action='store_true', help='Run UE Uniscene')

    args = parser.parse_args()

    # init metric folder
    os.makedirs(os.path.join(args.input, 'metric'), exist_ok=True)

    if args.parse_detr3d:
        run_detr3d_parse(args)

    if not args.parse_tensorboard == '':
        run_tb_parse(args)

    if args.run_yolo_metric:
        run_yolo(args)


if __name__ == '__main__':
    import sys
    if len(sys.argv) == 1:
        sys.argv.extend(['-i', '/data/pvbconverter_18/2024_07_07_17_26_33_j6eGtParser', '-r'])
    predict_batch_images()
