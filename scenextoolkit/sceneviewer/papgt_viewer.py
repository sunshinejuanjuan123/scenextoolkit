#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2024-12-02 17:57:50
@Desc: 
"""

import os
import sys
import json
import jsonlines

import numpy as np
import pandas as pd

from typing import List, Union

from matplotlib import pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.widgets import Slider
from matplotlib.axes import Axes

from mapxtoolkit.mapparser.senseauto import element as Sense
from mapxtoolkit.mapquery import HDMapQuery
from mapxtoolkit.maprouting import HDMapRouting

import shapely


class PAPGTViewer:

    BACKGROUD_COLOR = 'w'
    LANE_LINE_COLOR = 'k'

    def __init__(self, inspva_path: str, gt_label_path: str, hdmap_path: str) -> None:

        self.inspva: pd.DataFrame = self._load_csv(inspva_path)

        self.ax: Axes = None
        self.fig, self.ax = plt.subplots(figsize=(16, 8))

        self.hdmap = HDMapQuery(hdmap_path)
        self.hdmap.init_transformer()

        self.routing = HDMapRouting(self.query,
                                    build_lane_graph=False,
                                    build_section_graph=True,
                                    topo_graph_use_turn_around_link=False,
                                    )

        self.gt_label = self._load_jsonlines(gt_label_path)
        self.total_frames = len(self.gt_label)

    @property
    def query(self) -> HDMapQuery:
        return self.hdmap

    def update_current_state(self, frame_idx: int) -> tuple:
        result = self._find_nearest_time_data_ns(self.gt_label[frame_idx]['timestamp'])
        # cur_lon_gcj, cur_lat_gcj = self.hdmap.tranform.offset.wgs2gcj(result['log'], result['lat'])
        cur_x, cur_y, _ = self.hdmap.tranform.LLH2ENU((result['log'], result['lat']))

        self._update_current_submap(cur_x, cur_y)

        self.cur_x = -cur_x
        self.cur_y = -cur_y
        self.cur_yaw = result['yaw'] - 3.14159 / 2

        cos_rg = np.cos(self.cur_yaw)
        sin_rg = np.sin(self.cur_yaw)

        self.rotation_matrix = np.array([[cos_rg, -sin_rg], [sin_rg, cos_rg]])

    def get_current_submap(self):
        lanelines = self.convert_enu_to_ego(self.nearby_lines)
        drivableareas = self.convert_enu_to_ego([*self.nearby_junctions, *self.nearby_sections])
        return lanelines, drivableareas

    def _update_current_submap(self, cur_x, cur_y):
        DISTANCE = 150

        self.current_section = self.query.get_current_section((cur_x, cur_y))
        self.current_junction = self.query.get_current_junction((cur_x, cur_y))

        self.nearby_junctions: List[Sense.Junction] = [self.hdmap.get_junction(jid) for jid in self.query.get_range_junction_ids((cur_x, cur_y), distance=DISTANCE)]
        self.nearby_junctions = [jun for jun in self.nearby_junctions if jun is not None]

        self.nearby_lines = set()
        self.nearby_sections: List[Sense.Section] = []

        nearby_section_ids = self.query.get_range_section_ids((cur_x, cur_y), distance=DISTANCE)

        for nearby_section_id in nearby_section_ids:

            if self.current_section is not None:

                # 当前在路段上时尝试导航到临近车道
                route_ids, _ = self.routing.get_routing(self.current_section._id, nearby_section_id, level='section')
                if route_ids is None:
                    route_ids, _ = self.routing.get_routing(nearby_section_id, self.current_section._id, level='section')
                    if route_ids is None:
                        # 排除掉不通的路段
                        continue

                if len(set(route_ids) - set(nearby_section_ids)) > 0:
                    # 排除掉途径非临近路段的车道
                    continue

            nearby_section = self.hdmap.get_section(nearby_section_id)

            if nearby_section is None:
                continue

            self.nearby_sections.append(nearby_section)

        for current_section in self.nearby_sections:
            if current_section is not None:
                for lane in current_section.lanes:
                    for line in [lane.left_line, lane.right_line, current_section.left_boundary_line, current_section.right_boundary_line]:  # 为简化代码，会重复判断
                        if (line is not None) and (not line.is_virtual):
                            self.nearby_lines.add(line)

    def convert_enu_to_ego(self, lines: List[Union[Sense.Line, Sense.Junction, Sense.Section]]):
        # 用于存储所有的线条
        all_lines = []

        # 遍历所有车道线
        for line in lines:
            # 获取车道线的几何信息
            if isinstance(line, Sense.Section):
                geometry = [*line.left_boundary_line.geometry, *reversed(line.right_boundary_line.geometry)]
            else:
                geometry = line.geometry

            if isinstance(line, Sense.Line):
                geometry2 = shapely.LineString([[point.x, point.y] for point in geometry])
            else:
                geometry2 = shapely.LineString([[point.x, point.y] for point in geometry] + [[geometry[0].x, geometry[0].y]])
            # 车道线的所有点
            points = np.array([[point.x, point.y] for point in geometry2.interpolate(np.linspace(0, 1, int(geometry2.length / 1)), True)])

            # 将点进行平移 (xg, yg)
            points_translated = points + np.array([self.cur_x, self.cur_y])

            # 旋转车道线的所有点
            rotated_points = []
            for point in points_translated:
                rotated_point = np.dot(self.rotation_matrix, point)  # 旋转点
                rotated_points.append(rotated_point)

            rotated_points = np.array(rotated_points)

            # 将旋转后的点添加到 LineCollection 中
            all_lines.append(rotated_points)

        return all_lines

    def _visualize_lane_lines(self, lines, frame_idx):
        """在 XY 平面绘制所有车道线，并增加平移和旋转操作，使用 LineCollection 提高绘图效率"""

        all_lines = self.convert_enu_to_ego(lines)

        # 创建 LineCollection 对象
        lc = LineCollection(all_lines, colors=self.LANE_LINE_COLOR, linestyles='--', linewidths=1)

        # 将 LineCollection 添加到轴
        self.ax.add_collection(lc)

    def _visualize_xy_frame(self, frame_idx):
        """在 XY 平面绘制一帧数据"""
        self.ax.scatter(0, 0, c='r')
        ego_v_x, ego_v_y, _ = self.gt_label[frame_idx]["ego_velocity"]
        rotated_point = np.dot(self.rotation_matrix, (ego_v_x, ego_v_y))
        ego_v_x, ego_v_y = rotated_point[:2]

        # 绘制速度方向箭头，起点为中心点
        self.ax.arrow(
            0,
            0,  # 箭头起点：矩形中心
            ego_v_x,
            ego_v_y,  # 箭头方向
            color='red',
            head_width=0.5,
            head_length=1.0,
            length_includes_head=True)

        for obj in self.gt_label[frame_idx]["Objects"]:
            bbox = obj["bbox3d"]
            velocity = obj["velocity"]
            vx, vy, _ = velocity

            # rotated_point = np.dot(self.rotation_matrix, (vx, vy))
            # vx, vy = rotated_point[:2]

            x, y, _, length, width, _, _, _, rotation_z = bbox  # 获取旋转角度
            label = obj["label"]
            obj_id = obj["id"]

            # 计算矩形中心点
            center_x = x
            center_y = y

            # 计算矩形的四个角点（XY平面投影）
            corners = np.array([[x - length / 2, y - width / 2], [x + length / 2, y - width / 2], [x + length / 2, y + width / 2], [x - length / 2, y + width / 2]])

            # 创建旋转矩阵（绕Z轴旋转）
            cos_theta = np.cos(rotation_z)
            sin_theta = np.sin(rotation_z)
            rotation_matrix = np.array([[cos_theta, -sin_theta], [sin_theta, cos_theta]])

            # rotated_point = np.dot(rotation_matrix, (vx, vy))
            # vx, vy = rotated_point[:2]

            # 将矩形的四个角点相对于中心点进行旋转
            rotated_corners = []
            for corner in corners:
                # 以矩形中心为原点进行平移和旋转
                translated_corner = corner - np.array([center_x, center_y])
                rotated_corner = np.dot(rotation_matrix, translated_corner)
                rotated_corners.append(rotated_corner + np.array([center_x, center_y]))

            rotated_corners = np.array(rotated_corners)

            # 绘制旋转后的矩形
            rect = plt.Polygon(rotated_corners, closed=True, edgecolor='r', fill=False, label=f"{label} ({obj_id})")
            self.ax.add_patch(rect)

            # 标注对象
            self.ax.text(center_x, center_y, f"{label} ({obj_id})", color='blue', fontsize=8, ha='center')

            # 绘制速度方向箭头，起点为中心点
            self.ax.arrow(
                center_x,
                center_y,  # 箭头起点：矩形中心
                vx,
                vy,  # 箭头方向
                color='green',
                head_width=0.5,
                head_length=1.0,
                length_includes_head=True)

    def _find_nearest_time_data_ns(self, target_ns: int):
        """
        读取 CSV 文件，给定纳秒级时间戳，返回该时间的 lat, log, yaw 数据。
        如果给定时间戳不在数据中，返回最近时间的数据。

        :param csv_file: CSV 文件路径
        :param target_ns: 目标时间戳，单位为纳秒
        :return: 最近时间戳的 lat, log, yaw 和时间
        """
        # # 读取 CSV 文件
        # self.inspva = pd.read_csv(csv_file)

        # # 转换时间列为纳秒级时间戳
        # self.inspva['gps_ns'] = pd.to_datetime(self.inspva['gps_time']).astype('int64')  # 转换为纳秒级时间戳

        # 计算时间差并找到最近的索引
        self.inspva['time_diff_ns'] = abs(self.inspva['gps_ns'] - target_ns - 8 * 3600 * 1e9)
        nearest_index = self.inspva['time_diff_ns'].idxmin()

        # 提取最近的时间点数据
        nearest_row = self.inspva.loc[nearest_index]
        return {'time': nearest_row['gps_time'], 'lat': nearest_row['lat(deg)'], 'log': nearest_row['log(deg)'], 'yaw': nearest_row['yaw(rad)']}

    @staticmethod
    def _load_jsonlines(file_path: str):
        """加载 JSONLines 文件中的所有数据"""
        with jsonlines.open(file_path) as reader:
            return list(reader)

    def _ax_config(self):
        self.ax.clear()
        self.ax.set_title("2D Bounding Boxes and Velocity Directions on XY Plane")
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        # ax.grid(True)
        self.ax.set_aspect('equal')
        self.ax.set_xlim(-120, 70)
        self.ax.set_ylim(-40, 40)
        self.ax.set_facecolor(self.BACKGROUD_COLOR)

    @staticmethod
    def _load_csv(csv_file):
        # 读取 CSV 文件
        df = pd.read_csv(csv_file)

        # 转换时间列为纳秒级时间戳
        df['gps_ns'] = pd.to_datetime(df['gps_time']).view('int64')  # 转换为纳秒级时间戳
        return df

    def run(self):
        """动态回放数据，支持滑块控制"""

        lines = [l for l in self.hdmap.lines.values() if not l.is_virtual]

        plt.subplots_adjust(bottom=0.2)  # 为滑块预留空间

        # 初始化第一帧
        self._ax_config()
        self.update_current_state(0)
        self._visualize_xy_frame(0)
        self._visualize_lane_lines(lines, 0)

        # 添加滑块
        ax_slider = plt.axes([0.2, 0.05, 0.65, 0.03])  # [left, bottom, width, height]
        slider = Slider(ax_slider, "Frame", 0, self.total_frames - 1, valinit=0, valstep=1)

        def update(val):
            """更新绘图到指定帧"""
            self._ax_config()
            frame_index = int(slider.val)
            self.update_current_state(frame_index)
            self._visualize_xy_frame(frame_index)
            self._visualize_lane_lines(lines, frame_index)
            self.fig.canvas.draw_idle()

        slider.on_changed(update)

        # 显示窗口
        plt.show()

    def generate_mapgt(self, save_mapgt_path: str):
        os.makedirs(os.path.dirname(save_mapgt_path), exist_ok=True)

        with open(save_mapgt_path, 'w') as f:
            for index, data in enumerate(self.gt_label):
                self.update_current_state(index)
                lanelines, drivableareas = self.get_current_submap()
                f.write(json.dumps(make_mapgt(data['timestamp'], lanelines, drivableareas), separators=(',', ':')))
                f.write("\n")


def make_mapgt(timestamp_ns: int, lines: List[np.ndarray], areas: List[np.ndarray]) -> dict:
    return {
        "timestamp_ns": timestamp_ns,
        "lane_lines": [line.tolist() for line in lines],
        "drivable_areas": [area.tolist() for area in areas],
    }


if __name__ == '__main__':
    if len(sys.argv) == 2:
        folder = sys.argv[1]
    else:
        folder = '/data/e2e/daytime_highway_sample00000'
        folder = '/data/e2e/daytime_urban_sample00000'
        folder = '/data/e2e/test_uniscene/2024_09_09_13_05_01_pilotGtParser'
        folder = '/data/pvbconverter_wenbo2/2024_11_04_16_12_00_pilotGtParser'
        folder = '/data/pvbconverter_18/2024_07_07_17_26_33_j6eGtParser'
    # inspva_path = os.path.join(folder, 'bynav_inspva.csv')
    # gt_label_path = os.path.join(folder, 'gt.jsonl')
    # hdmap_path = os.path.join(folder, 'clip_hdmap.json')

    inspva_path = os.path.join(folder, 'pilotGtParser', 'ved', 'bynav_inspva.csv')
    gt_label_path = os.path.join(folder, 'pvbGt', 'gt.jsonl')
    hdmap_path = os.path.join(folder, 'pilotGtParser', 'clip_hdmap.json')
    mapgt_path = os.path.join(folder, 'mapGt', 'gt.jsonl')

    viewer = PAPGTViewer(inspva_path, gt_label_path, hdmap_path)
    viewer.generate_mapgt(mapgt_path)
    viewer.run()
