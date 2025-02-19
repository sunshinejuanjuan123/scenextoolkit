import glob
import os
import sys
import time
import numpy as np
import copy
import matplotlib.pyplot as plt

from kuhn_munkres import KMMatcher

'''
pred = {
    boxes_3d: np.arrary, Nx9
    scores_3d: np.arrary, Nx1
    labels_3d: np.arrary, Nx1
    cams: {
        'center_camera_fov30': {
            'idx_2d': np.arrary, Mx1
            'labels_2d': np.arrary, Mx1
            'scores_2d': np.arrary, Mx1
            'bboxes_2d': np.arrary, Mx4
        }
    }
}

gt = {
    gt_bboxes_3d: np.arrary, Nx9
    scores_3d: np.arrary, Nx1
    gt_labels_3d: np.arrary, Nx1
    gt_names: list(string), N
    cams: {
        'center_camera_fov30': {
            'gt_idx_2d': np.arrary, Mx1
            'gt_labels_2d', np.arrary, Mx1
            'gt_bboxes_2d': np.arrary, Mx4
        }
    }
}

'''

def rotation_3d_in_axis(points,
                        angles,
                        axis=0,
                        clockwise=False):
    """Rotate points by angles according to axis.
    Args:
        points (np.ndarray | torch.Tensor | list | tuple ):
            Points of shape (N, M, 3).
        angles (np.ndarray | torch.Tensor | list | tuple | float):
            Vector of angles in shape (N,)
        axis (int, optional): The axis to be rotated. Defaults to 0.
        return_mat: Whether or not return the rotation matrix (transposed).
            Defaults to False.
        clockwise: Whether the rotation is clockwise. Defaults to False.
    Raises:
        ValueError: when the axis is not in range [0, 1, 2], it will
            raise value error.
    Returns:
        (torch.Tensor | np.ndarray): Rotated points in shape (N, M, 3).
    """
    batch_free = len(points.shape) == 2
    if batch_free:
        points = points[None]

    if isinstance(angles, float) or len(angles.shape) == 0:
        angles = np.onesl(points.shape[:1]) * angles

    assert len(points.shape) == 3 and len(angles.shape) == 1 \
        and points.shape[0] == angles.shape[0], f'Incorrect shape of points ' \
        f'angles: {points.shape}, {angles.shape}'

    assert points.shape[-1] in [2, 3], \
        f'Points size should be 2 or 3 instead of {points.shape[-1]}'

    rot_sin = np.sin(angles)
    rot_cos = np.cos(angles)
    ones = np.ones_like(rot_cos)
    zeros = np.zeros_like(rot_cos)

    if points.shape[-1] == 3:
        if axis == 1 or axis == -2:
            rot_mat_T = np.stack([
                np.stack([rot_cos, zeros, -rot_sin]),
                np.stack([zeros, ones, zeros]),
                np.stack([rot_sin, zeros, rot_cos])
            ])
        elif axis == 2 or axis == -1:
            rot_mat_T = np.stack([
                np.stack([rot_cos, rot_sin, zeros]),
                np.stack([-rot_sin, rot_cos, zeros]),
                np.stack([zeros, zeros, ones])
            ])
        elif axis == 0 or axis == -3:
            rot_mat_T = np.stack([
                np.stack([ones, zeros, zeros]),
                np.stack([zeros, rot_cos, rot_sin]),
                np.stack([zeros, -rot_sin, rot_cos])
            ])
        else:
            raise ValueError(f'axis should in range '
                             f'[-3, -2, -1, 0, 1, 2], got {axis}')
    else:
        rot_mat_T = np.stack([
            np.stack([rot_cos, rot_sin]),
            np.stack([-rot_sin, rot_cos])
        ])

    if clockwise:
        rot_mat_T = rot_mat_T.T

    if points.shape[0] == 0:
        points_new = points
    else:
        points_new = points @ rot_mat_T

    if batch_free:
        points_new = points_new[0]

    return points_new

def iou_bbox2d(bbox, bbox_candidates, iou_scale=1):
    ious = []
    if bbox_candidates.shape[0] == 0:
        return np.array([], dtype=np.float32) 
    bbox = bbox * iou_scale
    bbox_candidates = bbox_candidates * iou_scale
    area1 = (bbox[2] - bbox[0]) * (bbox[3] - bbox[1])
    area2 = (bbox_candidates[:, 2] - bbox_candidates[:, 0]) * (bbox_candidates[:, 3] - bbox_candidates[:, 1])
    bbox_overlap = copy.deepcopy(bbox_candidates)
    bbox_overlap[:, 0][bbox_overlap[:, 0] < bbox[0]] = bbox[0]
    bbox_overlap[:, 1][bbox_overlap[:, 1] < bbox[1]] = bbox[1]
    bbox_overlap[:, 2][bbox_overlap[:, 2] > bbox[2]] = bbox[2]
    bbox_overlap[:, 3][bbox_overlap[:, 3] > bbox[3]] = bbox[3]
    overlap_area = (bbox_overlap[:, 2] - bbox_overlap[:, 0]) * (bbox_overlap[:, 3] - bbox_overlap[:, 1])
    overlap_area[bbox_overlap[:, 2] < bbox_overlap[:, 0]] = 0
    overlap_area[bbox_overlap[:, 3] < bbox_overlap[:, 1]] = 0
    ious = overlap_area / (area1 + area2 - overlap_area)
    return ious

class Camera2DBasedEval:
    def __init__(self, pred_label_path, gt_label_path, label_format, save_loc, 
                 iou_2d_threshold=0.5,
                 distance_threshold=0.1, 
                 classes=['VEHICLE_CAR', 'VEHICLE_TRUCK', 'BIKE_BICYCLE', 'PEDESTRIAN'],
                 score_threshold=0.0, point_cloud_range=None, run=True, area_name="full_zone",
                 metric=[],
                 filter_fov=None,
                 with_velocity=False):

        # Initialize
        self.save_loc = save_loc
        self.distance_threshold_sq = distance_threshold # distance_threshold**2
        self.distance_threshold_ate = 0.2  # used for ate calculation
        self.iou_2d_threshold = iou_2d_threshold
        self.score_threshold = score_threshold
        self.point_cloud_range = point_cloud_range
        self.classes = classes
        self.total_N_pos = 0
        self.results_dict = {}
        self.area_name = area_name
        self.metric = metric
        self.filter_fov=filter_fov
        self.with_velocity=with_velocity
        os.makedirs(os.path.join(self.save_loc, self.area_name), exist_ok=True)
        self.prediction_dim = 9
        for frame_predictions in pred_label_path:
            if len(frame_predictions['boxes_3d']) > 0:
                self.prediction_dim = frame_predictions['boxes_3d'].shape[1]
                break
        for single_class in classes:
            class_dict = {}
            class_dict['class'] = single_class
            class_dict['T_p'] = np.empty((0, 6))
            class_dict['gt'] = np.empty((0, 5))
            class_dict['total_N_pos'] = 0
            class_dict['result'] = np.empty((0, 5))
            class_dict['outputs'] = []
            class_dict['precision'] = []
            class_dict['recall'] = []
            class_dict['T_p_ate'] = np.empty((0, self.prediction_dim))
            class_dict['gt_ate'] = np.empty((0, 7))
            class_dict['result_ate'] = np.empty((0, 5))
            self.results_dict[single_class] = class_dict
        single_class = 'ALL'
        class_dict = {}
        class_dict['class'] = single_class
        class_dict['T_p'] = np.empty((0, 6))
        class_dict['gt'] = np.empty((0, 5))
        class_dict['total_N_pos'] = 0
        class_dict['result'] = np.empty((0, 5))
        class_dict['outputs'] = []
        class_dict['precision'] = []
        class_dict['recall'] = []
        class_dict['T_p_ate'] = np.empty((0, self.prediction_dim))
        class_dict['gt_ate'] = np.empty((0, 7))
        class_dict['result_ate'] = np.empty((0, 5))
        self.results_dict[single_class] = class_dict

        # metric results
        self.metric_results = {}
        for single_class in classes:
            self.metric_results[single_class] = {}
        self.metric_results['ALL'] = {}

        # matched_results, -1: ignore; 1: TP; 0: FP
        self.metric_results['matched_results'] = [-1 * np.ones(len(prediction)) for prediction in pred_label_path]
        self.metric_results['matched_gt'] = [-1 * np.ones(len(gt)) for gt in gt_label_path]

        # Run
        if run:
            self.time = time.time()
            self.evaluate(pred_label_path, gt_label_path, label_format)

    def get_metric_results(self):
        return self.metric_results

    def evaluate(self, all_predictions, all_gts, label_format):
        num_examples = len(all_predictions)
        print("Starting evaluation for {} file predictions".format(num_examples))
        print("--------------------------------------------")

        ## Check missing files
        print("Confirmation prediction ground truth file pairs.")

        ## Evaluate matches
        print("Evaluation examples")
        frame_index = 0
        for predictions, ground_truth in zip(all_predictions, all_gts):
            matched_result_all = -1 * np.ones(predictions['labels_3d'].size)
            matched_gt_all = -1 * np.ones(ground_truth['gt_labels_3d'].size)
            if self.point_cloud_range is not None:
                predictions, ground_truth, \
                    valid_pred_index, valid_gt_index = self.filter_by_range(predictions, 
                                                                            ground_truth, 
                                                                            point_range=self.point_cloud_range)
            if self.filter_fov is not None:
                predictions, ground_truth, \
                    valid_pred_index_fov, valid_gt_index_fov = self.filter_by_fov(predictions, 
                                                                                  ground_truth, 
                                                                                  cameras=self.filter_fov)
                valid_pred_index = valid_pred_index[valid_pred_index_fov]
                valid_gt_index = valid_gt_index[valid_gt_index_fov]
            matched_result, matched_gt = self.eval_pair(predictions, ground_truth, cameras=self.filter_fov)
            if self.point_cloud_range is not None:
                matched_result_all[valid_pred_index] = matched_result
                matched_gt_all[valid_gt_index] = matched_gt
            else:
                matched_result_all = matched_result
                matched_gt_all = matched_gt
                
            self.metric_results['matched_results'][frame_index] = matched_result_all
            self.metric_results['matched_gt'][frame_index] = matched_gt_all
            frame_index += 1
        
        print("\nDone!")
        print("----------------------------------")
        
        ## Calculate
        for single_class in self.classes:
            class_dict = self.results_dict[single_class]
            print("Calculating metrics for {} class".format(single_class))
            print("----------------------------------")
            print("Number of ground truth labels: ", class_dict['total_N_pos'])
            print("Number of detections:  ", np.sum(class_dict['result'][:, 0] >= 0))
            print("Number of true positives:  ", np.sum(class_dict['result'][:, 0] == 1))
            print("Number of false positives:  ", np.sum(class_dict['result'][:, 0] == 0))
            self.metric_results[single_class]["gt_num"] = class_dict[
                'total_N_pos']
            self.metric_results[single_class]["pred_num"] = class_dict[
                'result'].shape[0]
            self.metric_results[single_class]["tp_num"] = np.sum(
                class_dict['result'][:, 0] == 1)
            self.metric_results[single_class]["fp_num"] = np.sum(
                class_dict['result'][:, 0] == 0)
            self.metric_results[single_class]["match_pair"] = class_dict['result']
            self.metric_results[single_class]["outputs"] = class_dict['outputs']
            if class_dict['total_N_pos'] == 0:
                print("No detections for this class!")
                print(" ")
                continue
            ## Recall Precision
            self.compute_recall_precision(single_class)
            if "Recall" in self.metric:
                print('Recall: %.3f ' % self.metric_results[single_class]["recall_range"][-1])
                self.metric_results[single_class]['recall'] = self.metric_results[single_class]["recall_range"][-1]
            if "Precision" in self.metric:
                print('Precision: %.3f ' % self.metric_results[single_class]["precision_range"][-1])
                self.metric_results[single_class]['precision'] = self.metric_results[single_class]["precision_range"][-1]
            ## AP
            if "AP" in self.metric or "mAP" in self.metric:
                self.compute_ap_curve(class_dict)
                ap = self.compute_mean_ap(class_dict['precision'], class_dict['recall'])
                print('AP: %.3f ' % ap)
                self.metric_results[single_class]["ap"] = ap
            if "F1" in self.metric:
                f1 = self.compute_f1_score(class_dict['precision'], class_dict['recall'])
                print('F1 Score: %.3f ' % f1)
                self.metric_results[single_class]["f1_score"] = f1
                print(' ')
            ## Positive Thresholds

            if "ASE_L1" in self.metric:
            # ASE_L1(Average Shape Error L1 Distance)
                shape_error, shape_error_pct = self.compute_shape_error(
                    class_dict['T_p_ate'], class_dict['gt_ate'])
                print('Average Shape Error length [m]: {:.4f}, percentage {:.2f}%'.format(
                    shape_error[0], shape_error_pct[0]*100))
                print('Average Shape Error width [m]: {:.4f}, percentage {:.2f}%'.format(
                    shape_error[1], shape_error_pct[1]*100))
                print('Average Shape Error height [m]: {:.4f}, percentage {:.2f}%'.format(
                    shape_error[2], shape_error_pct[2]*100))
                self.metric_results[single_class]["average_shape_error"] = shape_error
                self.metric_results[single_class]["ase_length"] = shape_error[0]
                self.metric_results[single_class]["ase_width"] = shape_error[1]
                self.metric_results[single_class]["ase_height"] = shape_error[2]
                self.metric_results[single_class]["average_shape_error_pct"] = [err_pct*100  for err_pct in shape_error_pct]
                self.metric_results[single_class]["ase_pct_length"] = shape_error_pct[0]*100
                self.metric_results[single_class]["ase_pct_width"] = shape_error_pct[1]*100
                self.metric_results[single_class]["ase_pct_height"] = shape_error_pct[2]*100
            
            if "ATE_X" in self.metric:
                # ATE X
                ate_x, ate_x_pct = self.compute_ate_x(
                    class_dict['T_p_ate'], class_dict['gt_ate'])
                print('Average X-axis Translation Error [m]:  {:.4f}, percentage {:.2f}%'.format(
                    ate_x, ate_x_pct*100))
                self.metric_results[single_class]["ate_x"] = ate_x
                self.metric_results[single_class]["ate_x_pct"] = ate_x_pct*100
            
            if "ATE_Y" in self.metric:
                # ATE Y
                ate_y, ate_y_pct = self.compute_ate_y(
                    class_dict['T_p_ate'], class_dict['gt_ate'])
                print('Average Y-axis Translation Error [m]:  {:.4f}, percentage {:.2f}%'.format(
                    ate_y, ate_y_pct*100))
                self.metric_results[single_class]["ate_y"] = ate_y
                self.metric_results[single_class]["ate_y_pct"] = ate_y_pct*100
            # # ATE 2D
            # ate2d, ate2d_pct = self.compute_ate2d(
            #     class_dict['T_p_ate'], class_dict['gt_ate'])
            # print('Average 2D Translation Error [m]:  {:.4f}, percentage {:.2f}%'.format(
            #     ate2d, ate2d_pct*100))
            # self.metric_results[single_class]["ate_2d"] = ate2d
            # self.metric_results[single_class]["ate_2d_pct"] = ate2d_pct*100
            # # ATE 3D
            # ate3d, ate3d_pct = self.compute_ate3d(
            #     class_dict['T_p_ate'], class_dict['gt_ate'])
            # print('Average 3D Translation Error [m]:  {:.4f}, percentage {:.2f}%'.format(
            #     ate3d, ate3d_pct*100))
            # self.metric_results[single_class]["ate_3d"] = ate3d
            # self.metric_results[single_class]["ate_3d_pct"] = ate3d_pct*100
            # # ASE
            # ase = self.compute_ase(class_dict['T_p_ate'], class_dict['gt_ate'])
            # print('Average Scale Error:  %.4f ' % ase)
            # self.metric_results[single_class]["ase"] = ase
            if "AOE" in self.metric:
                # AOE
                aoe = self.compute_aoe(class_dict['T_p_ate'], class_dict['gt_ate'])
                print('Average Orientation Error [rad]:  {:.4f}, [degree] {:.4f}'.format(
                    aoe, aoe * 180 / np.pi))
                self.metric_results[single_class]["aoe_rad"] = aoe
                self.metric_results[single_class]["aoe_degree"] = aoe * 180 / np.pi
            print(" ")

        # Do ALL class evaluation
        single_class = 'ALL'
        class_dict = self.results_dict[single_class]
        print("Calculating metrics for {} class".format(single_class))
        print("----------------------------------")
        print("Number of ground truth labels: ", class_dict['total_N_pos'])
        print("Number of detections:  ", np.sum(class_dict['result'][:, 0] >= 0))
        print("Number of true positives:  ", np.sum(class_dict['result'][:, 0] == 1))
        print("Number of false positives:  ", np.sum(class_dict['result'][:, 0] == 0))
        self.metric_results[single_class]["gt_num"] = class_dict[
            'total_N_pos']
        self.metric_results[single_class]["pred_num"] = class_dict[
            'result'].shape[0]
        self.metric_results[single_class]["tp_num"] = np.sum(
            class_dict['result'][:, 0] == 1)
        self.metric_results[single_class]["fp_num"] = np.sum(
            class_dict['result'][:, 0] == 0)
        self.metric_results[single_class]["match_pair"] = class_dict['result']
        self.metric_results[single_class]["outputs"] = class_dict['outputs']
        if class_dict['total_N_pos'] == 0:
            print("No detections for this class!")
            print(" ")
            self.time = float(time.time() - self.time)
            print("Total evaluation time: %.5f " % self.time)
            return
        
        self.compute_recall_precision(single_class)
        if "AllClass-Recall" in self.metric:
            print('AllClass-Recall: %.3f ' % self.metric_results[single_class]["recall_range"][-1])
            self.metric_results[single_class]['recall'] = self.metric_results[single_class]["recall_range"][-1]
        if "AllClass-Precision" in self.metric:
            print('AllClass-Precision: %.3f ' % self.metric_results[single_class]["precision_range"][-1])
            self.metric_results[single_class]['precision'] = self.metric_results[single_class]["precision_range"][-1]

        ## AP
        if "AP" in self.metric or "mAP" in self.metric:
            self.compute_ap_curve(class_dict)
            ap = self.compute_mean_ap(class_dict['precision'], class_dict['recall'])
            print('AP: %.3f ' % ap)
            self.metric_results[single_class]["ap"] = ap

        if "Macro-F1" in self.metric:
            f1 = 0
            cls_cnt = 0
            for cls in self.classes:
                if "f1_score" in self.metric_results[cls]:
                    f1 += self.metric_results[cls]["f1_score"]
                    cls_cnt += 1
            if cls_cnt > 0:
                f1 = f1 / cls_cnt
            print('Macro-F1 Score: %.3f ' % f1)
            self.metric_results[single_class]["macro_f1_score"] = f1
        
        if "Micro-F1" in self.metric:
            recall, precision = self.metric_results[single_class]["recall_range"][-1], self.metric_results[single_class]["precision_range"][-1]
            f1 = self.compute_f1_score(precision, recall)
            print('Micro-F1 Score: %.3f ' % f1)
            self.metric_results[single_class]["micro_f1_score"] = f1
        
        # if "AllClass-Precision" in self.metric:
        #     recall, precision = self.compute_recall_precision_allclass()
        #     print('AllClass-Precision Score: %.3f ' % precision)
        #     self.metric_results[single_class]["precision"] = precision

        if "CenterErr" in self.metric:
            mae, rmse, mape = self.compute_center_error(class_dict['T_p_ate'], class_dict['gt_ate'])
            self.metric_results[single_class]["CenterErr"] = {}
            self.metric_results[single_class]["CenterErr"]['mae'] = mae
            self.metric_results[single_class]["CenterErr"]['rmse'] = rmse
            self.metric_results[single_class]["CenterErr"]['mape'] = mape
            print('CenterErr[x, y, z] mae: %.3f %.3f %.3f' % (mae[0], mae[1], mae[2]))
            print('CenterErr[x, y, z] rmse: %.3f %.3f %.3f' % (rmse[0], rmse[1], rmse[2]))
            print('CenterErr[x, y, z] mape: %.3f %.3f %.3f' % (mape[0], mape[1], mape[2]))
        
        if "DirErr" in self.metric:
            mae, rmse, mape = self.compute_direction_error(class_dict['T_p_ate'], class_dict['gt_ate'])
            self.metric_results[single_class]["DirErr"] = {}
            self.metric_results[single_class]["DirErr"]['mae'] = mae
            self.metric_results[single_class]["DirErr"]['rmse'] = rmse
            self.metric_results[single_class]["DirErr"]['mape'] = mape
            print('DirErr[rad] mae: %.3f ' % mae)
            print('DirErr[rad] rmse: %.3f ' % rmse)
            print('DirErr[rad] mape: %.3f ' % mape)

        if "SizeErr" in self.metric:
            mae, rmse, mape = self.compute_size_error(class_dict['T_p_ate'], class_dict['gt_ate'])
            self.metric_results[single_class]["SizeErr"] = {}
            self.metric_results[single_class]["SizeErr"]['mae'] = mae
            self.metric_results[single_class]["SizeErr"]['rmse'] = rmse
            self.metric_results[single_class]["SizeErr"]['mape'] = mape
            print('SizeErr[length, width, height, volume] mae: %.3f %.3f %.3f %.3f' % (mae[0], mae[1], mae[2], mae[3]))
            print('SizeErr[length, width, height, volume] rmse: %.3f %.3f %.3f %.3f' % (rmse[0], rmse[1], rmse[2], rmse[3]))
            print('SizeErr[length, width, height, volume] mape: %.3f %.3f %.3f %.3f' % (mape[0], mape[1], mape[2], mape[3]))

        if "BEVAlignNearestCornerErr" in self.metric:
            mae, rmse, mape = self.compute_bev_align_nearest_corner_error(class_dict['T_p_ate'], class_dict['gt_ate'])
            self.metric_results[single_class]["BEVAlignNearestCornerErr"] = {}
            self.metric_results[single_class]["BEVAlignNearestCornerErr"]['mae'] = mae
            self.metric_results[single_class]["BEVAlignNearestCornerErr"]['rmse'] = rmse
            self.metric_results[single_class]["BEVAlignNearestCornerErr"]['mape'] = mape
            print('BEVAlignNearestCornerErr[x, y] mae: %.3f %.3f' % (mae[0], mae[1]))
            print('BEVAlignNearestCornerErr[x, y] rmse: %.3f %.3f' % (rmse[0], rmse[1]))
            print('BEVAlignNearestCornerErr[x, y] mape: %.3f %.3f' % (mape[0], mape[1]))

        self.time = float(time.time() - self.time)
        print("Total evaluation time: %.5f " % self.time)

    def compute_recall_precision(self, single_class):
        match_pair = self.metric_results[single_class]['match_pair']
        tp = match_pair[match_pair[:, 0] == 1]
        fp = match_pair[match_pair[:, 0] == 0]
        gt = match_pair[(match_pair[:, 0] == 1) + (match_pair[:, 0] == -1)]
        pred = match_pair[match_pair[:, 0] >= 0]
        self.metric_results[single_class]["fp_pred"] = np.array([sum((fp[:, 2] > i*10) * (fp[:, 2] <= (i+1)*10)) for i in range(20)])            
        self.metric_results[single_class]["fp_gt"] = np.array([sum((fp[:, 3] > i*10) * (fp[:, 3] <= (i+1)*10)) for i in range(20)])
        self.metric_results[single_class]["tp_pred"] = np.array([sum((tp[:, 2] > i*10) * (tp[:, 2] <= (i+1)*10)) for i in range(20)])
        self.metric_results[single_class]["tp_gt"] = np.array([sum((tp[:, 3] > i*10) * (tp[:, 3] <= (i+1)*10)) for i in range(20)])
        self.metric_results[single_class]["pred"] = np.array([sum((pred[:, 2] > i*10) * (pred[:, 2] <= (i+1)*10)) for i in range(20)])
        self.metric_results[single_class]["gt"] = np.array([sum((gt[:, 3] > i*10) * (gt[:, 3] <= (i+1)*10)) for i in range(20)])
        self.metric_results[single_class]["recall_ring"] = self.metric_results[single_class]["tp_gt"] / (self.metric_results[single_class]["gt"] + 1e-5)
        self.metric_results[single_class]["recall_range"] = np.array([sum(tp[:, 3] < i*10) / (sum(gt[:, 3] < i*10) + 1e-5)for i in range(20)])
        self.metric_results[single_class]["precision_ring"] = self.metric_results[single_class]["tp_pred"] / (self.metric_results[single_class]["pred"] + 1e-5)
        self.metric_results[single_class]["precision_range"] = np.array([sum(tp[:, 2] < i*10) / (sum(pred[:, 2] < i*10) + 1e-5) for i in range(20)])
            
        plt.figure()
        l1, = plt.plot([10*i for i in range(self.metric_results[single_class]["recall_ring"].shape[0])], 
                self.metric_results[single_class]["recall_ring"])

        l3, = plt.plot([10*i for i in range(self.metric_results[single_class]["precision_ring"].shape[0])],
                self.metric_results[single_class]["precision_ring"])

        plt.legend(handles=[l1, l3],
                labels=['recall_range', 'precision_range'],
                loc='best')
        plt.title(single_class + "_pr_ring")
        plt.xlabel("distance")
        plt.ylabel("percentage")
        plt.savefig(os.path.join(self.save_loc, single_class + "_pr_ring.png"))
        plt.close()
        
        plt.figure()
        l2, = plt.plot([10*i for i in range(self.metric_results[single_class]["recall_range"].shape[0])],
                self.metric_results[single_class]["recall_range"])
        l4, = plt.plot([10*i for i in range(self.metric_results[single_class]["precision_range"].shape[0])],
                self.metric_results[single_class]["precision_range"])
        plt.legend(handles=[l2, l4],
                labels=['recall_range', 'precision_range'],
                loc='best')
        plt.title(single_class + "_pr_range")
        plt.xlabel("distance")
        plt.ylabel("percentage")
        plt.savefig(os.path.join(self.save_loc, self.area_name, single_class + "_pr_range.png"))
        plt.close()

    def compute_ap_curve(self, class_dict):
        t_pos = 0
        class_dict['precision'] = np.ones(class_dict['result'].shape[0]+2)
        class_dict['recall'] = np.zeros(class_dict['result'].shape[0]+2)
        sorted_detections = class_dict['result'][(-class_dict['result'][:, 3]).argsort(), :]
        for i, (result_bool, result_score, _, _, _) in enumerate(sorted_detections):
            if result_bool == 1:
                t_pos += 1
            class_dict['precision'][i+1] = t_pos / (i + 1)
            class_dict['recall'][i+1] = t_pos / class_dict['total_N_pos']
        class_dict['precision'][i+2] = 0
        class_dict['recall'][i+2] = class_dict['recall'][i+1]

        ## Plot
        plt.figure()
        plt.plot(class_dict['recall'], class_dict['precision'])
        plt.xlabel('Recall')
        plt.ylabel('Precision')
        plt.title('Precision Recall curve for {} Class'.format(class_dict['class']))
        plt.xlim([0, 1])
        plt.ylim([0, 1.05])
        plt.savefig(os.path.join(self.save_loc, self.area_name, class_dict['class'] + "_pr_curve.png"))
        plt.close()

    def compute_f1_score(self, precision, recall):
        p, r = precision[(precision+recall) > 0], recall[(precision+recall) > 0]
        f1_scores = 2 * p * r / (p + r)
        try:
            f1_score = np.max(f1_scores)
        except:
            f1_score = 0
        return f1_score

    def compute_mean_ap(self, precision, recall, precision_threshold=0.0, recall_threshold=0.0):
        mean_ap = 0
        threshold_mask = np.logical_and(precision > precision_threshold,
                                        recall > recall_threshold)
        # calculate mean AP
        precision = precision[threshold_mask]
        recall = recall[threshold_mask]
        if len(recall) == 0:
            return 0
        recall_diff = np.diff(recall)
        precision_diff = np.diff(precision)
        # Square area under curve based on i+1 precision, then linear difference in precision
        mean_ap = np.sum(precision[1:]*recall_diff - recall_diff*precision_diff/2)
        # We need to divide by (1-recall_threshold) to make the max possible mAP = 1. In practice threshold by the first
        # considered recall value (threshold = 0.1 -> first considered value may be = 0.1123)
        mean_ap = mean_ap/(1-recall[0])
        return mean_ap

    def compute_shape_error(self, predictions, ground_truth):
        # l1 distance shape
        shape_error = np.mean(np.abs(predictions[:, 3:6] - ground_truth[:, 3:6]), axis=0)
        shape_error_pct = np.mean(np.abs(predictions[:, 3:6] - ground_truth[:, 3:6]) / np.abs(ground_truth[:, 3:6]), axis=0)
        return shape_error, shape_error_pct

    def compute_center_error(self, predictions, ground_truth):
        # l1 distance x-axis
        error = np.abs(predictions[:, :3] - ground_truth[:, :3])
        mae = np.mean(error, 0)
        rmse = np.sqrt(np.mean(error**2, 0))
        mape = np.mean(error / np.abs(ground_truth[:, :3]), 0)
        return mae, rmse, mape

    def compute_direction_error(self, predictions, ground_truth):
        '''
        error: direction[rad]
        '''
        error = ground_truth[:,6] - predictions[:,6]
        error = np.abs((error + np.pi) % (2*np.pi) - np.pi)
        mae = np.mean(error)
        rmse = np.sqrt(np.mean(error**2, 0))
        mape = np.mean(error / 2*np.pi, 0)
        return mae, rmse, mape

    def compute_size_error(self, predictions, ground_truth):
        '''
        error: width, length, height, volume
        '''
        pred_volume = np.abs(predictions[:, 3:4] * predictions[:, 4:5] * predictions[:, 5:6])
        gt_volume = np.abs(ground_truth[:, 3:4] * ground_truth[:, 4:5] * ground_truth[:, 5:6])
        pred = np.concatenate([predictions[:, 3:6], pred_volume], -1)
        gt = np.concatenate([ground_truth[:, 3:6], gt_volume], -1)
        error = np.abs(pred - gt)
        mae = np.mean(error, axis=0)
        rmse = np.sqrt(np.mean(error**2, 0))
        mape = np.mean(error / np.abs(gt), 0)
        return mae, rmse, mape

    def compute_bev_align_nearest_corner_error(self, predictions, ground_truth):
        predictions[:, :3]
        corners_norm = np.stack(np.unravel_index(np.arange(8), [2] * 3), axis=1).astype(int)
        corners_norm = corners_norm[[0, 1, 3, 2, 4, 5, 7, 6]]
        corners_norm = corners_norm - np.array([0.5, 0.5, 0]).reshape(1,3)

        pred_corners = predictions[..., 3:6].reshape([-1, 1, 3]) * corners_norm.reshape([1, 8, 3])
        pred_corners = rotation_3d_in_axis(pred_corners, predictions[:, 6], axis=2, clockwise=True)
        pred_corners = pred_corners + predictions[:, :3].reshape(-1, 1, 3) # N, 8, 3
        pred_corners_dist2 = np.sum(pred_corners**2, -1)
        pred_corners_idx = [np.arange(pred_corners_dist2.shape[0]), np.argmin(pred_corners_dist2, -1)]
        pred_corners_closest = pred_corners[pred_corners_idx]

        gt_corners = ground_truth[..., 3:6].reshape([-1, 1, 3]) * corners_norm.reshape([1, 8, 3])
        gt_corners = rotation_3d_in_axis(gt_corners, ground_truth[:, 6], axis=2, clockwise=True)
        gt_corners = gt_corners + ground_truth[:, :3].reshape(-1, 1, 3) # N, 8, 3
        gt_corners_dist2 = np.sum(gt_corners**2, -1)
        gt_corners_idx = [np.arange(gt_corners_dist2.shape[0]), np.argmin(gt_corners_dist2, -1)]
        gt_corners_closest = gt_corners[gt_corners_idx]

        error = np.abs(pred_corners_closest[:, :2] - gt_corners_closest[:, :2])
        mae = np.mean(error, axis=0)
        rmse = np.sqrt(np.mean(error**2, 0))
        mape = np.mean(error / np.abs(gt_corners_closest[:, :2]), 0)
        return mae, rmse, mape

    def compute_ate_x(self, predictions, ground_truth):
        # l1 distance x-axis
        mean_ate_x = np.mean(np.abs(predictions[:, :1] - ground_truth[:, :1]))
        ate_x_pct = np.abs(predictions[:, :1] - ground_truth[:, :1]) / np.abs(ground_truth[:, :1])
        # filter result that is not correct
        ate_x_pct = ate_x_pct[ate_x_pct<10]
        mean_ate_x_pct = np.mean(ate_x_pct)
        return mean_ate_x, mean_ate_x_pct

    def compute_ate_y(self, predictions, ground_truth):
        # l1 distance y-axis
        mean_ate_y = np.mean(np.abs(predictions[:, 1:2] - ground_truth[:, 1:2]))
        ate_y_pct = np.abs(predictions[:, 1:2] - ground_truth[:, 1:2]) / np.abs(ground_truth[:, 1:2])
        # filter result that is not correct
        ate_y_pct = ate_y_pct[ate_y_pct<10]
        mean_ate_y_pct = np.mean(ate_y_pct)
        return mean_ate_y, mean_ate_y_pct

    def compute_ate2d(self, predictions, ground_truth):
        # euclidean distance 3d
        mean_ate2d = np.mean(np.linalg.norm(
            predictions[:, :2] - ground_truth[:, :2], axis=-1))
        mean_ate2d_pct = np.mean(np.linalg.norm(
            predictions[:, :2] - ground_truth[:, :2], axis=-1) / np.linalg.norm(ground_truth[:, :2], axis=-1))
        return mean_ate2d, mean_ate2d_pct

    def compute_ate3d(self, predictions, ground_truth):
        # euclidean distance 2d
        mean_ate3d = np.mean(np.linalg.norm(
            predictions[:, :3] - ground_truth[:, :3], axis=-1))
        mean_ate3d_pct = np.mean(np.linalg.norm(
            predictions[:, :3] - ground_truth[:, :3], axis=-1) / np.linalg.norm(ground_truth[:, :3], axis=-1))
        return mean_ate3d, mean_ate3d_pct

    def compute_ase(self, predictions, ground_truth):
        # simplified iou where boxes are centered and aligned with eachother
        pred_vol = predictions[:, 3]*predictions[:, 4]*predictions[:, 5]
        gt_vol = ground_truth[:, 3]*ground_truth[:, 4]*ground_truth[:, 5]
        iou3d = np.mean(1 - np.minimum(pred_vol, gt_vol)/np.maximum(pred_vol, gt_vol))
        return iou3d

    def compute_aoe(self, predictions, ground_truth):
        err = ground_truth[:,6] - predictions[:,6]
        aoe = np.mean(np.abs((err + np.pi) % (2*np.pi) - np.pi))
        return aoe
    
    def match_pair_iou_2d(self, pred_label, gt_label, threshold=0.5, iou_scale=1.0):
        '''
        return
            true_preds, [[x,y,w,h,score,idx]]
            corresponding_gt, [[x,y,w,h,idx], ...]
            result_score, [[is_matched, pred_idx, gt_idx, score, match_score], ...]
        '''
        true_preds = np.empty((0, 6))
        corresponding_gt = np.empty((0, 5))
        result_score = np.empty((0, 5))
        # calculate similarity between predictions and gts
        score_metric = np.zeros((pred_label.shape[0], gt_label.shape[0]))
        gts_visited = np.ones(len(gt_label)) * -1
        for gt_idx in range(len(gt_label)):
            ious = iou_bbox2d(gt_label[gt_idx, :4], pred_label[..., :4], iou_scale=iou_scale)
            score_metric[:, gt_idx] = ious

        # km
        km_matcher = KMMatcher()
        score_metric = score_metric.transpose()
        km_matcher.setInformationMatrix(score_metric)
        km_matcher.processKM()
        matched_result = km_matcher.getMatchedResult()

        # process matched results
        for pred_idx in range(matched_result.size):
            gt_idx = matched_result[pred_idx]
            # matched
            if gt_idx >= 0:
                if score_metric[gt_idx][pred_idx] > threshold:
                    gts_visited[gt_idx] = 1
                    true_preds = np.vstack(
                        (true_preds, pred_label[pred_idx].reshape(-1, 1).T))
                    corresponding_gt = np.vstack(
                        (corresponding_gt, gt_label[gt_idx]))

                    # Store score for mAP
                    # TP
                    result_score = np.vstack(
                        (result_score, np.array([[1, pred_label[pred_idx, -1], gt_label[gt_idx, -1], pred_label[pred_idx, 4], score_metric[gt_idx][pred_idx]]])))
                else:
                    # FP
                    result_score = np.vstack(
                        (result_score, np.array([[0, pred_label[pred_idx, -1], gt_label[gt_idx, -1], pred_label[pred_idx, 4], score_metric[gt_idx][pred_idx]]])))
            else:
                # FP
                result_score = np.vstack(
                        (result_score, np.array([[0, pred_label[pred_idx, -1], -1, pred_label[pred_idx, 4], 0]])))

        for gt_idx in range(len(gts_visited)):
            if gts_visited[gt_idx] == 1:
                continue
            result_score = np.vstack(
                    (result_score, np.array([[-1, -1, gt_label[gt_idx, -1], 0, 0]])))

        return true_preds, corresponding_gt, result_score

    def eval_pair(self, pred_label, gt_label, cameras=None):
        matched_result = np.zeros(pred_label['labels_3d'].size)
        matched_gt = np.zeros(gt_label['gt_labels_3d'].size)
        classes = self.classes + ["ALL"]
        iou_2d_thresholds = self.iou_2d_threshold
        if type(iou_2d_thresholds) == list:
            iou_2d_thresholds = self.iou_2d_threshold + [0.5]
        for class_id, single_class in enumerate(classes):
            '''
            'idx_2d': np.arrary, Mx1
            'labels_2d': np.arrary, Mx1
            'scores_2d': np.arrary, Mx1
            'bboxes_2d': np.arrary, Mx4
            '''
            all_cam_pred_array_3d = []
            all_cam_pred_array = []
            all_cam_gt_array_3d = []
            all_cam_gt_array = []
            all_cam_result_score = []
            if cameras is None:
                cameras_name=pred_label['cams']
            else:
                cameras_name=cameras
            for cam in cameras_name:
                labels_2d = np.array(pred_label['cams'][cam]['labels_2d']).reshape(-1)
                preds = np.concatenate([pred_label['cams'][cam]['bboxes_2d'].reshape(-1, 4),
                                        pred_label['cams'][cam]['scores_2d'].reshape(-1, 1), 
                                        pred_label['cams'][cam]['idx_2d'].reshape(-1, 1)], -1)
                if single_class != "ALL":
                    preds = preds[labels_2d == class_id]
                gt_labels_2d = gt_label['cams'][cam]['gt_labels_2d'].reshape(-1)
                gts = np.concatenate([gt_label['cams'][cam]['gt_bboxes_2d'].reshape(-1, 4), gt_label['cams'][cam]['gt_idx_2d'].reshape(-1, 1)], -1)
                if single_class != "ALL":
                    gts = gts[gt_labels_2d == class_id]

                # import pdb; pdb.set_trace()
                iou_2d_threshold = iou_2d_thresholds if type(iou_2d_thresholds) != list else iou_2d_thresholds[class_id]
                '''
                true_preds, [[x,y,w,h,score,idx]]
                corresponding_gt, [[x,y,w,h,idx], ...]
                result_score, [[is_matched, pred_idx, gt_idx, score, match_score], ...]
                '''
                pred_array, gt_array, result_score = self.match_pair_iou_2d(preds, gts, threshold=iou_2d_threshold, iou_scale=1.0)
                pred_array_3d = pred_label['boxes_3d'][pred_array[:, -1].astype(int)]
                gt_array_3d = gt_label['gt_bboxes_3d'][gt_array[:, -1].astype(int)]
                # import pdb; pdb.set_trace()
                all_cam_pred_array.append(pred_array)
                all_cam_pred_array_3d.append(pred_array_3d)
                all_cam_gt_array.append(gt_array)
                all_cam_gt_array_3d.append(gt_array_3d)
                all_cam_result_score.append(result_score)
                # self.results_dict[single_class]['total_N_pos'] += gts.shape[0]
            
            # remove duplicate
            # result_score, [[is_matched, pred_idx, gt_idx, score, match_score], ...]
            if single_class != "ALL":
                self.results_dict[single_class]['total_N_pos'] += (gt_label['gt_labels_3d'] == class_id).sum()
            else:
                self.results_dict[single_class]['total_N_pos'] += gt_label['gt_labels_3d'].size

            all_cam_pred_array = np.concatenate(all_cam_pred_array, 0)
            all_cam_pred_array_3d = np.concatenate(all_cam_pred_array_3d, 0)
            all_cam_gt_array = np.concatenate(all_cam_gt_array, 0)
            all_cam_gt_array_3d = np.concatenate(all_cam_gt_array_3d, 0)
            all_cam_result_score = np.concatenate(all_cam_result_score, 0)

            all_cam_pred_array_unique = [np.empty([0, 6])]
            all_cam_pred_array_3d_unique = [np.empty([0, self.prediction_dim])]
            all_cam_gt_array_unique = [np.empty([0, 5])]
            if self.with_velocity:
                all_cam_gt_array_3d_unique = [np.empty([0, 9])]
            else:
                all_cam_gt_array_3d_unique = [np.empty([0, 7])]

            for idx in np.unique(all_cam_pred_array[:, -1]):
                all_cam_pred_array_unique.append(all_cam_pred_array[all_cam_pred_array[:, -1] == idx][0:1])
                all_cam_pred_array_3d_unique.append(all_cam_pred_array_3d[all_cam_pred_array[:, -1] == idx][0:1])
                all_cam_gt_array_unique.append(all_cam_gt_array[all_cam_pred_array[:, -1] == idx][0:1])
                all_cam_gt_array_3d_unique.append(all_cam_gt_array_3d[all_cam_pred_array[:, -1] == idx][0:1])
            all_cam_pred_array = np.concatenate(all_cam_pred_array_unique, 0)
            all_cam_pred_array_3d = np.concatenate(all_cam_pred_array_3d_unique, 0)
            all_cam_gt_array = np.concatenate(all_cam_gt_array_unique, 0)
            all_cam_gt_array_3d = np.concatenate(all_cam_gt_array_3d_unique, 0)
            all_cam_gt_array_3d = all_cam_gt_array_3d[..., :7]

            all_cam_result_score_unique = [np.empty([0, 5])]
            all_cam_result_score_matched_pred = all_cam_result_score[all_cam_result_score[:, 0] == 1]
            all_cam_result_score_unmatched_pred = all_cam_result_score[all_cam_result_score[:, 0] == 0]
            all_cam_result_score_unmatched_gt = all_cam_result_score[all_cam_result_score[:, 0] == -1]

            '''unique preds'''
            # remove same pred match same gt more than one time in different camera
            all_cam_result_score_matched_unique = [np.empty([0, 5])]
            for idx in np.unique(all_cam_result_score_matched_pred[:, 1]):
                tmp_matched = all_cam_result_score_matched_pred[all_cam_result_score_matched_pred[:, 1] == idx]
                max_match_score_idx = np.argmax(tmp_matched[:, -1])
                all_cam_result_score_matched_unique.append(tmp_matched[max_match_score_idx:max_match_score_idx+1])
            all_cam_result_score_matched_pred = np.concatenate(all_cam_result_score_matched_unique, 0)

            # remove different pred match same gt
            all_cam_result_score_matched_unique = [np.empty([0, 5])]
            for idx in np.unique(all_cam_result_score_matched_pred[:, 2]):
                tmp_matched = all_cam_result_score_matched_pred[all_cam_result_score_matched_pred[:, 2] == idx]
                max_match_score_idx = np.argmax(tmp_matched[:, -1])
                all_cam_result_score_matched_unique.append(tmp_matched[max_match_score_idx:max_match_score_idx+1])
            all_cam_result_score_matched_pred = np.concatenate(all_cam_result_score_matched_unique, 0)
            all_cam_result_score_unique.extend(all_cam_result_score_matched_unique)

            # unmatched preds
            for idx in np.unique(all_cam_result_score_unmatched_pred[:, 1]):
                # If the object is matched once in any camera, it would be considerred as matched.
                if idx in all_cam_result_score_matched_pred[:, 1]:
                    continue
                unmatched_tmp = all_cam_result_score_unmatched_pred[all_cam_result_score_unmatched_pred[:, 1] == idx][0:1]
                unmatched_tmp[0, 2] = -1
                all_cam_result_score_unique.append(unmatched_tmp)
            all_cam_result_score_unique = np.concatenate(all_cam_result_score_unique, 0)

            '''unique gt'''
            for idx in np.unique(all_cam_result_score_unique[:, 2]):
                all_cam_result_score_unmatched_gt = all_cam_result_score_unmatched_gt[all_cam_result_score_unmatched_gt[:, 2] != idx]
            all_cam_result_score_unmatched_gt_unique = [np.empty([0, 5])]
            for idx in np.unique(all_cam_result_score_unmatched_gt[:, 2]):
                all_cam_result_score_unmatched_gt_unique.append(all_cam_result_score_unmatched_gt[all_cam_result_score_unmatched_gt[:, 2] == idx][0:1])
            all_cam_result_score_unmatched_gt_unique = np.concatenate(all_cam_result_score_unmatched_gt_unique, 0)
            all_cam_result_score = np.concatenate([all_cam_result_score_unique, all_cam_result_score_unmatched_gt_unique], 0)

            # add to existing results
            self.results_dict[single_class]['T_p'] = np.vstack((self.results_dict[single_class]['T_p'], all_cam_pred_array))
            self.results_dict[single_class]['gt'] = np.vstack((self.results_dict[single_class]['gt'], all_cam_gt_array))
            self.results_dict[single_class]['result'] = np.vstack((self.results_dict[single_class]['result'],
                                                                   all_cam_result_score))

            # add to existing results
            self.results_dict[single_class]['T_p_ate'] = np.vstack((self.results_dict[single_class]['T_p_ate'], all_cam_pred_array_3d))
            self.results_dict[single_class]['gt_ate'] = np.vstack((self.results_dict[single_class]['gt_ate'], all_cam_gt_array_3d))
            self.results_dict[single_class]['result_ate'] = np.vstack((self.results_dict[single_class]['result_ate'],
                                                                   all_cam_result_score))

            # self.results_dict[single_class]['outputs'].append(
            #     {
            #         "pred_3d": all_cam_pred_array_3d,
            #         "pred_2d": all_cam_pred_array,
            #         "gt_3d": all_cam_gt_array_3d,
            #         "gt_2d": all_cam_gt_array,
            #         "pred_label": pred_label,
            #         "gt_label": gt_label,
            #     }
            # )
            for match_res in all_cam_result_score:
                if int(match_res[0]) == 1:
                    matched_result[int(match_res[1])] = 1
                    matched_gt[int(match_res[2])] = 1
                elif int(match_res[0]) == 0:
                    matched_result[int(match_res[1])] = 0
                elif int(match_res[0]) == -1:
                    matched_gt[int(match_res[2])] = 0

        return matched_result, matched_gt

    def match_pairs(self, pred_label, gt_label):
        true_preds = np.empty((0, 8))
        corresponding_gt = np.empty((0, 7))
        result_score = np.empty((0, 2))
        # Initialize matching loop
        match_incomplete = True
        while match_incomplete and gt_label.shape[0] > 0:
            match_incomplete = False
            for gt_idx, single_gt_label in enumerate(gt_label):
                # Check is any prediction is in range
                distance_sq_array = (single_gt_label[0] - pred_label[:, 0])**2 + (single_gt_label[1] - pred_label[:, 1])**2
                # If there is a prediction in range, pick closest
                if np.any(distance_sq_array < self.distance_threshold_sq):
                    min_idx = np.argmin(distance_sq_array)
                    # Store true prediction
                    true_preds = np.vstack((true_preds, pred_label[min_idx, :].reshape(-1, 1).T))
                    corresponding_gt = np.vstack((corresponding_gt, gt_label[gt_idx]))

                    # Store score for mAP
                    result_score = np.vstack((result_score, np.array([[1, pred_label[min_idx, 7]]])))

                    # Remove prediction and gt then reset loop
                    pred_label = np.delete(pred_label, obj=min_idx, axis=0)
                    gt_label = np.delete(gt_label, obj=gt_idx, axis=0)
                    match_incomplete = True
                    break

        # If there were any false detections, add them.
        if pred_label.shape[0] > 0:
            false_positives = np.zeros((pred_label.shape[0], 2))
            false_positives[:, 1] = pred_label[:, 7]
            result_score = np.vstack((result_score, false_positives))
        return true_preds, corresponding_gt, result_score

    def match_pairs_km(self, pred_label, gt_label, distance_threshold=0.1):
        true_preds = np.empty((0, 8))
        corresponding_gt = np.empty((0, 7))
        result_score = np.empty((0, 5))
        # calculate similarity between predictions and gts
        score_metric = np.zeros((len(pred_label), len(gt_label)))
        gts_visited = np.ones(len(gt_label)) * -1
        for gt_idx in range(len(gt_label)):
            distance = np.linalg.norm(
                gt_label[gt_idx, :2] - pred_label[:, :2], axis=-1)
            score_metric[:, gt_idx] = 1. / distance

        # km
        km_matcher = KMMatcher()
        score_metric = score_metric.transpose()
        km_matcher.setInformationMatrix(score_metric)
        km_matcher.processKM()
        matched_result = km_matcher.getMatchedResult()

        # process matched results
        for pred_idx in range(matched_result.size):
            gt_idx = matched_result[pred_idx]
            pred_distance = np.linalg.norm(pred_label[pred_idx, :2])
            if gt_idx >= 0:
                gt_distance = np.linalg.norm(gt_label[gt_idx, :2])
                if distance_threshold == "small_object":
                    if gt_distance < 50:
                        threshold = -0.0006389*gt_distance**2 + 0.22733382*gt_distance + 0.27651913
                        threshold = 1/threshold
                    else:
                        threshold = 1. / (10 + 0.2 * (gt_distance - 50))
                else:
                    threshold = 1. / (distance_threshold * gt_distance)
                
                if score_metric[gt_idx][pred_idx] > threshold:
                    gts_visited[gt_idx] = 1
                    true_preds = np.vstack(
                        (true_preds, pred_label[pred_idx, :].reshape(-1, 1).T))
                    corresponding_gt = np.vstack(
                        (corresponding_gt, gt_label[gt_idx]))

                    # Store score for mAP
                    result_score = np.vstack(
                        (result_score, np.array([[1, pred_label[pred_idx, 7], pred_distance, gt_distance, 1/score_metric[gt_idx][pred_idx]]])))
                else:
                    # FP
                    result_score = np.vstack(
                        (result_score, np.array([[0, pred_label[pred_idx, 7], pred_distance, gt_distance, 1/score_metric[gt_idx][pred_idx]]])))
            else:
                # FP
                result_score = np.vstack(
                    (result_score, np.array([[0, pred_label[pred_idx, 7], pred_distance, -1, -1]])))

        for gt_idx in range(len(gts_visited)):
            if gts_visited[gt_idx] == 1:
                continue
            gt_distance = np.linalg.norm(gt_label[gt_idx, :2])
            result_score = np.vstack(
                    (result_score, np.array([[-1, -1, -1, gt_distance, -1]])))



        return true_preds, corresponding_gt, result_score

    def filter_by_range(self,
                        pred_label,
                        gt_label,
                        point_range=[-50, -50, -5.0, 50, 50, 3.0]):
        pred_label = copy.deepcopy(pred_label)
        gt_label = copy.deepcopy(gt_label)
        
        valid_gt_index = self.is_inside_point_cloud_range(gt_label['gt_bboxes_3d'][:, :3].astype(np.float32), point_range)

        for camera_name in gt_label["cams"]:
            gt_idx_2d = []
            gt_labels_2d = [np.empty([0])]
            gt_bboxes_2d = [np.empty([0, 4])]
            for i, obj_idx in enumerate(valid_gt_index):
                if obj_idx in gt_label["cams"][camera_name]['gt_idx_2d']:
                    gt_idx_2d.append(i)
                    i_2d = gt_label["cams"][camera_name]['gt_idx_2d'] == obj_idx
                    gt_labels_2d.append(gt_label["cams"][camera_name]['gt_labels_2d'][i_2d])
                    gt_bboxes_2d.append(gt_label["cams"][camera_name]['gt_bboxes_2d'][i_2d])
            gt_label["cams"][camera_name]['gt_idx_2d'] = np.array(gt_idx_2d)
            gt_label["cams"][camera_name]['gt_labels_2d'] = np.concatenate(gt_labels_2d)
            gt_label["cams"][camera_name]['gt_bboxes_2d'] = np.concatenate(gt_bboxes_2d, 0)
        gt_label['gt_bboxes_3d'] = gt_label['gt_bboxes_3d'][valid_gt_index]
        gt_label['gt_names'] = np.array(gt_label['gt_names'])[valid_gt_index].tolist()
        gt_label['gt_labels_3d'] = gt_label['gt_labels_3d'][valid_gt_index]

        # filter by gt range
        if gt_label['gt_bboxes_3d'].size == 0:
            pred_point_range = [0, 0, 0, 0, 0, 0]
        else:
            pred_point_range = [
                max(gt_label['gt_bboxes_3d'][:, 0].min(), point_range[0] + 10) - 10,
                max(gt_label['gt_bboxes_3d'][:, 1].min(), point_range[1] + 10) - 10,
                point_range[2],
                min(gt_label['gt_bboxes_3d'][:, 0].max(), point_range[3] - 10) + 10,
                min(gt_label['gt_bboxes_3d'][:, 1].max(), point_range[4] - 10) + 10,
                point_range[5]]
            
        valid_pred_index = self.is_inside_point_cloud_range(pred_label['boxes_3d'][:, :3].astype(np.float32), pred_point_range)

        for camera_name in pred_label["cams"]:
            pred_idx_2d = []
            pred_labels_2d = [np.empty([0])]
            pred_scores_2d = [np.empty([0])]
            pred_bboxes_2d = [np.empty([0, 4])]
            for i, obj_idx in enumerate(valid_pred_index):
                if obj_idx in pred_label["cams"][camera_name]['idx_2d']:
                    pred_idx_2d.append(i)
                    i_2d = pred_label["cams"][camera_name]['idx_2d'] == obj_idx
                    pred_labels_2d.append(pred_label["cams"][camera_name]['labels_2d'][i_2d])
                    pred_bboxes_2d.append(pred_label["cams"][camera_name]['bboxes_2d'][i_2d])
                    pred_scores_2d.append(pred_label["cams"][camera_name]['scores_2d'][i_2d])
            pred_label["cams"][camera_name]['idx_2d'] = np.array(pred_idx_2d)
            pred_label["cams"][camera_name]['labels_2d'] = np.concatenate(pred_labels_2d)
            pred_label["cams"][camera_name]['scores_2d'] = np.concatenate(pred_scores_2d)
            pred_label["cams"][camera_name]['bboxes_2d'] = np.concatenate(pred_bboxes_2d, 0)
        pred_label['boxes_3d'] = pred_label['boxes_3d'][valid_pred_index]
        pred_label['scores_3d'] = pred_label['scores_3d'][valid_pred_index]
        pred_label['labels_3d'] = pred_label['labels_3d'][valid_pred_index]
    
        return pred_label, gt_label, valid_pred_index, valid_gt_index

    def filter_by_fov(self,
                        pred_label,
                        gt_label,
                        cameras):
        pred_label = copy.deepcopy(pred_label)
        gt_label = copy.deepcopy(gt_label)

        valid_gt_index=[]
        valid_gt_index_dict={}
        for camera_name in gt_label["cams"]:
            if camera_name in cameras:
                for obj_idx in gt_label["cams"][camera_name]['gt_idx_2d']:
                    if obj_idx not in valid_gt_index_dict:
                        valid_gt_index_dict[obj_idx]=len(valid_gt_index)
                        valid_gt_index.append(obj_idx)
            else:
                gt_label["cams"][camera_name]['gt_idx_2d']=np.array([])
                gt_label["cams"][camera_name]['gt_labels_2d']=np.empty([0])
                gt_label["cams"][camera_name]['gt_bboxes_2d']=np.empty([0,4])
        gt_label['gt_bboxes_3d'] = gt_label['gt_bboxes_3d'][valid_gt_index]
        gt_label['gt_names'] = np.array(gt_label['gt_names'])[valid_gt_index].tolist()
        gt_label['gt_labels_3d'] = gt_label['gt_labels_3d'][valid_gt_index]
        for camera_name in gt_label["cams"]:
            for i in range(len(gt_label["cams"][camera_name]['gt_idx_2d'])):
                obj_idx=gt_label["cams"][camera_name]['gt_idx_2d'][i]
                gt_label["cams"][camera_name]['gt_idx_2d'][i]=valid_gt_index_dict[obj_idx]

        
        pred_cameras=cameras
        if gt_label['gt_bboxes_3d'].size == 0:
            pred_cameras=[]

        valid_pred_index=[]
        valid_pred_index_dict={}

        for camera_name in pred_label["cams"]:
            if camera_name in pred_cameras:
                for obj_idx in pred_label["cams"][camera_name]['idx_2d']:
                    if obj_idx not in valid_pred_index_dict:
                        valid_pred_index_dict[obj_idx]=len(valid_pred_index)
                        valid_pred_index.append(obj_idx)
            else:
                pred_label["cams"][camera_name]['idx_2d'] = np.array([])
                pred_label["cams"][camera_name]['labels_2d'] = np.empty([0])
                pred_label["cams"][camera_name]['scores_2d'] = np.empty([0])
                pred_label["cams"][camera_name]['bboxes_2d'] = np.empty([0, 4])
        pred_label['boxes_3d'] = pred_label['boxes_3d'][valid_pred_index]
        pred_label['scores_3d'] = pred_label['scores_3d'][valid_pred_index]
        pred_label['labels_3d'] = pred_label['labels_3d'][valid_pred_index]
        for camera_name in pred_label["cams"]:
            for i in range(len(pred_label["cams"][camera_name]['idx_2d'])):
                obj_idx=pred_label["cams"][camera_name]['idx_2d'][i]
                pred_label["cams"][camera_name]['idx_2d'][i]=valid_pred_index_dict[obj_idx]
    
        return pred_label, gt_label, valid_pred_index, valid_gt_index

    def is_inside_point_cloud_range(self, point, point_range):
        return np.where(
            (point[:, 0] <= point_range[3]) * (point[:, 0] >= point_range[0]) \
            * (point[:, 1] <= point_range[4]) * (point[:, 1] >= point_range[1]) \
                * (point[:, 2] <= point_range[5]) * (point[:, 2] >= point_range[2])
            )[0].tolist()
