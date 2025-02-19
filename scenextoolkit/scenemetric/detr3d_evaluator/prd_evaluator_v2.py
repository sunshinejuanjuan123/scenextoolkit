import os
import sys
import shutil
import argparse
import copy

import numpy as np
import mmcv
from mmcv import Config, DictAction

proj_dir = os.getcwd()
lod_dir = os.path.join(
    proj_dir, 'internal_code/custom_eval/3d_lidar_detection_evaluation')
sys.path.append(proj_dir)
sys.path.append(lod_dir)

from nuscenes_eval_core_v2 import NuScenesEval  # noqa

CLASS_MAPPING = ['VEHICLE_CAR', 'VEHICLE_TRUCK', 'BIKE_BICYCLE', 'PEDESTRIAN']
# CLASS_MAPPING = ['VEHICLE_CAR', 'VEHICLE_TRUCK', 'PEDESTRIAN', 'PEDESTRIAN']
CLASS_MAPPING_GT = {'VEHICLE_CAR': 'VEHICLE_CAR',
                    'VEHICLE_TRUCK': 'VEHICLE_TRUCK',
                    'BIKE_BICYCLE': 'PEDESTRIAN',
                    'PEDESTRIAN': 'PEDESTRIAN'}

SUB_CLASS_MAPPING = {
    0: 'VEHICLE_CAR',
    1: 'VEHICLE_CAR',
    2: 'VEHICLE_CAR',
    3: 'VEHICLE_TRUCK',
    4: 'VEHICLE_TRUCK',
    5: 'VEHICLE_TRUCK',
    6: 'VEHICLE_TRUCK',
    7: 'VEHICLE_CAR',  # VEHICLE_ADAS_TRICYCLE （无车顶蓬三轮车&人力三轮车等）
    8: 'VEHICLE_CAR',  # VEHICLE_ADAS_CYCLE_CAR （带车顶篷三轮车&快递车等）
    9: 'VEHICLE_CAR',  # VEHICLE_ADAS_OTHERS （其他，特种车辆、异形载重货车）
    10: 'BIKE_BICYCLE',
    11: 'PEDESTRIAN'
}

CATEGORY_MAPPING = {
    'MOTOR': 'ignore',
    'ignore': 'ignore',
    'VEHICLE': 'VEHICLE_CAR',
    'VEHICLE_TRUCK': 'VEHICLE_TRUCK',
    'BIKE': 'BIKE_BICYCLE',
    'BIKE_BIKEBIG': 'BIKE_BICYCLE',

    'VEHICLE_CAR': 'VEHICLE_CAR',
    'VEHICLE_SUV': 'VEHICLE_CAR',
    'VEHICLE_MPV': 'VEHICLE_CAR',
    'SMALL_TRUCK': 'VEHICLE_TRUCK',
    'SMALL_VAN': 'VEHICLE_TRUCK',
    'HUGE_TRUCK': 'VEHICLE_TRUCK',
    'VEHICLE_BUS': 'VEHICLE_TRUCK',
    'SHEDLESS_TRIKE': 'VEHICLE_CAR',  # VEHICLE_ADAS_TRICYCLE （无车顶蓬三轮车&人力三轮车等）
    'COVERED_TRIKE': 'VEHICLE_CAR',  # VEHICLE_ADAS_CYCLE_CAR （带车顶篷三轮车&快递车等）
    'SPECIAL_VEHICLE': 'VEHICLE_CAR',  # VEHICLE_ADAS_OTHERS （其他，特种车辆、异形载重货车）
    'BIKE_BICYCLE': 'BIKE_BICYCLE',
    'PEDESTRIAN': 'PEDESTRIAN'
}


class PRDEvaluator():

    def __init__(self, data_infos, pred, point_cloud_range,
                 save_path='work_dirs/nview', score_threshold=0.0, metric=[],
                 cls_conf_threshold=0.3, cls_iou_threshold=0.5, with_velocity=False, class_mapping=None) -> None:
        self.point_cloud_range = point_cloud_range
        self.score_threshold = score_threshold
        self.gt = data_infos
        self.pred = pred
        self.save_path = save_path
        self.metric = metric
        self.cls_conf_threshold = cls_conf_threshold
        self.cls_iou_threshold = cls_iou_threshold
        self.with_velocity = with_velocity
        self.CLASS_MAPPING = CLASS_MAPPING
        if class_mapping is not None:
            self.CLASS_MAPPING = class_mapping

    def nusenseeval(self, point_cloud_range, distance_threshold, metric=[]):
        print("point_cloud_range: ", point_cloud_range)
        print("distance_threshold: ", distance_threshold)
        evaluator = NuScenesEval(self.predictions,
                                 self.gts,
                                 'class x y z l w h r score',
                                 self.save_path,
                                 distance_threshold=distance_threshold,
                                 point_cloud_range=point_cloud_range,
                                 metric=metric)
        return evaluator

    def evaluate_internal_data(self, eval_gop=False):
        gt_save_path = os.path.join(self.save_path, 'gt')
        pred_save_path = os.path.join(self.save_path, 'pred')
        self.convert_results(gt_save_path, pred_save_path)

        # temp = sys.stdout
        # save_res_path = os.path.join(self.save_path,'result.txt')
        # print('save result:',save_res_path)
        # f=open(save_res_path,'w')
        # sys.stdout = f

        print('==============================================================')
        print('==============================================================')
        print('==============================================================')
        print('==================== standard evaluation =====================')
        print('==============================================================')
        print('==============================================================')
        print('==============================================================')
        # run evaluation
        print("self.point_cloud_range: ", self.point_cloud_range)
        eval_results = {}
        matched_results = None
        matched_gt = None
        if eval_gop:
            evaluator = NuScenesEval(self.predictions,
                                     self.gts,
                                     'class x y z l w h r score vx vy',
                                     self.save_path,
                                     distance_threshold=0.2,
                                     classes=['CONE', 'ISOLATION_BARRER', 'POLE',
                                              'BARRIER', 'TRIANGLE_WARNING', 'CONSTRUCTION_SIGN',
                                              'PARKING_LOCK', 'BARRIER_GATE', 'CART', 'ANIMAL'],
                                     point_cloud_range=self.point_cloud_range)
            eval_results.update(evaluator.get_metric_results())
            matched_results = eval_results['matched_results']
            matched_gt = eval_results['matched_gt']
        evaluator = NuScenesEval(self.predictions,
                                 self.gts,
                                 'class x y z l w h r score vx vy',
                                 self.save_path,
                                 distance_threshold=0.1,
                                 classes=['VEHICLE_CAR', 'VEHICLE_TRUCK'],
                                 point_cloud_range=self.point_cloud_range,
                                 matched_results=matched_results,
                                 matched_gt=matched_gt)
        eval_results.update(evaluator.get_metric_results())
        evaluator = NuScenesEval(self.predictions,
                                 self.gts,
                                 'class x y z l w h r score vx vy',
                                 self.save_path,
                                 distance_threshold=0.2,
                                 classes=['BIKE_BICYCLE', 'PEDESTRIAN'],
                                 point_cloud_range=self.point_cloud_range,
                                 matched_results=eval_results['matched_results'],
                                 matched_gt=eval_results['matched_gt'])
        eval_results.update(evaluator.get_metric_results())

        # planning ADE、FDE、MR
        if self.pred[0].get('pts_bbox', None) is not None:
            tmp_pred = self.pred[0]['pts_bbox']
        else:
            tmp_pred = self.pred[0]
        if 'plan_pos' in tmp_pred:
            ade, fde = self.compute_ade_fde()
            print('ADE: {:.2f}, FDE: {:.2f}'.format(ade, fde))

        # self.print_table(eval_results)
        # f.close()
        # sys.stdout = temp
        mmcv.dump(eval_results, os.path.join(self.save_path,
                                             'eval_results.json'))

        simplified_results = {}
        for single_class in self.CLASS_MAPPING:
            simplified_results.update({
                single_class: {
                    key: value
                    for key, value in eval_results[single_class].items() if isinstance(value, np.ndarray) == False
                }
            })
        return simplified_results

    def evaluate_customize_class(self, evaluate_args=[]):
        """
            evaluate data with customized class
            evaluate_args(list): each element is a dict of params using in one evaluator
        """
        gt_save_path = os.path.join(self.save_path, 'gt')
        pred_save_path = os.path.join(self.save_path, 'pred')
        self.convert_results(gt_save_path, pred_save_path)

        # temp = sys.stdout
        # save_res_path = os.path.join(self.save_path,'result.txt')
        # print('save result:',save_res_path)
        # f=open(save_res_path,'w')
        # sys.stdout = f

        print('==============================================================')
        print('==============================================================')
        print('==============================================================')
        print('==================== standard evaluation =====================')
        print('==============================================================')
        print('==============================================================')
        print('==============================================================')
        # run evaluation
        print("self.point_cloud_range: ", self.point_cloud_range)
        eval_results = {'matched_results': None, 'matched_gt': None}
        for class_group in evaluate_args:
            evaluator = NuScenesEval(self.predictions,
                                     self.gts,
                                     'class x y z l w h r score vx vy',
                                     self.save_path,
                                     distance_threshold=class_group.get('distance_threshold', 0.2),
                                     classes=class_group.get('classes', ['VEHICLE_CAR', 'VEHICLE_TRUCK']),
                                     point_cloud_range=self.point_cloud_range,
                                     matched_results=eval_results['matched_results'],
                                     matched_gt=eval_results['matched_gt'])
            eval_results.update(evaluator.get_metric_results())

        # planning ADE、FDE、MR
        if self.pred[0].get('pts_bbox', None) is not None:
            tmp_pred = self.pred[0]['pts_bbox']
        else:
            tmp_pred = self.pred[0]
        if 'plan_pos' in tmp_pred:
            ade, fde = self.compute_ade_fde()
            print('ADE: {:.2f}, FDE: {:.2f}'.format(ade, fde))

        # self.print_table(eval_results)
        # f.close()
        # sys.stdout = temp
        mmcv.dump(eval_results, os.path.join(self.save_path,
                                             'eval_results.json'))

        simplified_results = {}
        for single_class in self.CLASS_MAPPING:
            simplified_results.update({
                single_class: {
                    key: value
                    for key, value in eval_results[single_class].items() if isinstance(value, np.ndarray) == False
                }
            })
        return simplified_results

    def evaluate_main_class(self):
        """
            evaluate data with customized class
            evaluate_args(list): each element is a dict of params using in one evaluator
        """
        gt_save_path = os.path.join(self.save_path, 'gt')
        pred_save_path = os.path.join(self.save_path, 'pred')
        self.convert_results(gt_save_path, pred_save_path, map2cate=True)

        # temp = sys.stdout
        # save_res_path = os.path.join(self.save_path,'result.txt')
        # print('save result:',save_res_path)
        # f=open(save_res_path,'w')
        # sys.stdout = f

        print('==============================================================')
        print('==============================================================')
        print('==============================================================')
        print('==================== standard evaluation =====================')
        print('==============================================================')
        print('==============================================================')
        print('==============================================================')
        # run evaluation
        print("self.point_cloud_range: ", self.point_cloud_range)
        eval_results = {'matched_results': None, 'matched_gt': None}
        evaluator = NuScenesEval(self.predictions,
                                 self.gts,
                                 'class x y z l w h r score vx vy',
                                 self.save_path,
                                 distance_threshold=0.1,
                                 classes=['VEHICLE_CAR', 'VEHICLE_TRUCK'],
                                 point_cloud_range=self.point_cloud_range,
                                 plot=True)
        eval_results.update(evaluator.get_metric_results())
        evaluator = NuScenesEval(self.predictions,
                                 self.gts,
                                 'class x y z l w h r score vx vy',
                                 self.save_path,
                                 distance_threshold=0.2,
                                 classes=['BIKE_BICYCLE', 'PEDESTRIAN'],
                                 point_cloud_range=self.point_cloud_range,
                                 matched_results=eval_results['matched_results'],
                                 matched_gt=eval_results['matched_gt'],
                                 plot=True)
        eval_results.update(evaluator.get_metric_results())

        # planning ADE、FDE、MR
        if self.pred[0].get('pts_bbox', None) is not None:
            tmp_pred = self.pred[0]['pts_bbox']
        else:
            tmp_pred = self.pred[0]
        if 'plan_pos' in tmp_pred:
            ade, fde = self.compute_ade_fde()
            print('ADE: {:.2f}, FDE: {:.2f}'.format(ade, fde))

        # self.print_table(eval_results)
        # f.close()
        # sys.stdout = temp
        mmcv.dump(eval_results, os.path.join(self.save_path,
                                             'eval_results_4cls.json'))

        simplified_results = {}
        for single_class in ['VEHICLE_CAR', 'VEHICLE_TRUCK', 'BIKE_BICYCLE', 'PEDESTRIAN']:
            simplified_results.update({
                single_class: {
                    key: value
                    for key, value in eval_results[single_class].items() if isinstance(value, np.ndarray) == False
                }
            })
        return simplified_results

    def run_nuscene_evaluation(self):
        gt_save_path = os.path.join(self.save_path, 'gt')
        pred_save_path = os.path.join(self.save_path, 'pred')

        # run evaluation
        NuScenesEval(self.predictions,
                     self.gts,
                     'class x y z l w h r vx vy score',
                     self.save_path,
                     max_range=50)
        return

    def convert_results(self, gt_save_path, pred_save_path, map2cate=False):
        if os.path.exists(gt_save_path):
            shutil.rmtree(gt_save_path)
        if os.path.exists(pred_save_path):
            shutil.rmtree(pred_save_path)
        os.makedirs(gt_save_path, exist_ok=True)
        os.makedirs(pred_save_path, exist_ok=True)

        # self.predictions = self.pred['pts_bbox']
        # self.gts = self.gt

        # for anno, pred in zip(self.gt, self.pred['pts_bbox']):
        #     anno['gt_bboxes_3d'] = anno['gt_bboxes_3d'].tensor.numpy()

        #     pred['boxes_3d'] = pred['boxes_3d'].tensor.numpy()
        #     pred['scores_3d'] = pred['scores_3d'].numpy()
        #     pred['labels_3d'] = pred['labels_3d'].numpy()

        # self.predictions_maincls = copy.deepcopy(self.predictions)
        # self.gts_maincls = copy.deepcopy(self.gts)

        # for anno, pred in zip(self.gts_maincls, self.predictions_maincls):
        #     anno['gt_names'] = [CLASS_MAPPING_GT[subtype] for subtype in anno['gt_names']]
        #     anno['gt_labels_3d'] = np.array([MAINCLASS2ID_MAPPING[CLASS_MAPPING_GT[ID2CLASS_MAPPING[subtype_id]]] for subtype_id in anno['gt_labels_3d']])

        self.predictions = []
        self.gts = []

        for anno, pred in zip(self.gt['infos'], self.pred):
            gt_bboxes = anno['gt_boxes']
            gt_velcoties = anno['velocity']
            gt_names = anno['gt_names']
            if pred.get('pts_bbox', None) is not None:
                pred_bboxes = pred['pts_bbox']['boxes_3d'].tensor.numpy()
                pred_scores = pred['pts_bbox']['scores_3d'].numpy()
                pred_labels = pred['pts_bbox']['labels_3d'].numpy()
            else:
                pred_bboxes = pred['boxes_3d'].tensor.numpy()
                pred_scores = pred['scores_3d'].numpy()
                pred_labels = pred['labels_3d'].numpy()

            valid_idx = pred_scores >= 0.3
            pred_bboxes = pred_bboxes[valid_idx]
            pred_scores = pred_scores[valid_idx]
            pred_labels = pred_labels[valid_idx]

            # prepare gt
            classes = []
            score = []
            x, y, z, r = [], [], [], []
            l, w, h = [], [], []
            vx, vy = [], []
            for gt_name, gt_bbox, gt_velcoty in zip(gt_names, gt_bboxes, gt_velcoties):
                # classes.append(str(CLASS_MAPPING_GT[gt_name]))
                if map2cate and gt_name in CATEGORY_MAPPING:
                    gt_name = CATEGORY_MAPPING[gt_name]
                classes.append(str(gt_name))
                x.append(gt_bbox[0])
                y.append(gt_bbox[1])
                z.append(gt_bbox[2])
                l.append(gt_bbox[3])
                w.append(gt_bbox[4])
                h.append(gt_bbox[5])
                r.append(gt_bbox[6])
                vx.append(gt_velcoty[0])
                vy.append(gt_velcoty[1])

            final_array = np.hstack(
                (np.array(classes).reshape(-1, 1), np.array(x).reshape(-1, 1),
                 np.array(y).reshape(-1, 1), np.array(z).reshape(-1, 1),
                 np.array(l).reshape(-1, 1), np.array(w).reshape(-1, 1),
                 np.array(h).reshape(-1, 1), np.array(r).reshape(-1, 1),
                 np.array(vx).reshape(-1, 1), np.array(vy).reshape(-1, 1)))
            self.gts.append(final_array)

            # prepare prediction
            classes = []
            score = []
            x, y, z, r = [], [], [], []
            l, w, h = [], [], []
            vx, vy = [], []
            for pred_label, pred_bbox, pred_score in zip(
                    pred_labels, pred_bboxes, pred_scores):
                name = self.CLASS_MAPPING[pred_label]
                if map2cate and name in CATEGORY_MAPPING:
                    name = CATEGORY_MAPPING[name]
                classes.append(str(name))
                x.append(pred_bbox[0])
                y.append(pred_bbox[1])
                z.append(pred_bbox[2])
                l.append(pred_bbox[3])
                w.append(pred_bbox[4])
                h.append(pred_bbox[5])
                r.append(pred_bbox[6])
                vx.append(pred_bbox[7])
                vy.append(pred_bbox[8])
                score.append(pred_score)

            final_array = np.hstack(
                (np.array(classes).reshape(-1, 1), np.array(x).reshape(-1, 1),
                 np.array(y).reshape(-1, 1), np.array(z).reshape(-1, 1),
                 np.array(l).reshape(-1, 1), np.array(w).reshape(-1, 1),
                 np.array(h).reshape(-1, 1), np.array(r).reshape(-1, 1), np.array(score).reshape(-1, 1),
                 np.array(vx).reshape(-1, 1), np.array(vy).reshape(-1, 1)))
            self.predictions.append(final_array)

    def compute_ade_fde(self):
        all_ade = []
        all_fde = []
        for anno, pred in zip(self.gt['infos'], self.pred):
            gt_plan_pos = np.array(anno['plan_pos'])  # 50,2

            if pred.get('pts_bbox', None) is not None:
                pred_plan_pos = pred['pts_bbox']['plan_pos'].numpy()  # 50,2
            else:
                pred_plan_pos = pred['plan_pos'].numpy()

            # ade
            err = pred_plan_pos - gt_plan_pos
            norm_err = np.linalg.norm(err, axis=1)
            ade = np.mean(norm_err)
            # fde
            fde = norm_err[-1]

            all_ade.append(ade)
            all_fde.append(fde)
        all_ade = sum(all_ade)/len(all_ade)
        all_fde = sum(all_fde)/len(all_fde)

        return all_ade, all_fde


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='evaluation')
    parser.add_argument('--config', help='config file in pickle format')
    parser.add_argument('--pred', help='output result file in pickle format')
    parser.add_argument('--eval_only',
                        action='store_true',
                        help='only do evaluation')
    parser.add_argument('--cfg-options',
                        nargs='+',
                        action=DictAction,
                        help='override some settings in the used config')
    args = parser.parse_args()

    cfg = Config.fromfile(args.config)
    if args.cfg_options is not None:
        cfg.merge_from_dict(args.cfg_options)

    pred = args.pred
    eval_only = args.eval_only
    internal_evaluator = PRDEvaluator(cfg, pred)
    if eval_only:
        internal_evaluator.run_nuscene_evaluation()
    else:
        internal_evaluator.evaluate_internal_data()
