
import os
import sys
import json
import jsonlines

import numpy as np
import pandas as pd

from scipy.spatial.transform import Rotation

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

    def __init__(self, gt_label_path: str, hdmap_path: str) -> None:

        self.ax: Axes = None
        self.fig, self.ax = plt.subplots(figsize=(16, 8))

        self.hdmap = HDMapQuery(hdmap_path)
        self.hdmap.init_transformer()

        self.routing = HDMapRouting(self.query,
                                    build_lane_graph=False,
                                    build_section_graph=True,
                                    topo_graph_use_turn_around_link=False,
                                    )

        self.gt_label = json.load(open(gt_label_path, "r"))
        self.total_frames = len(self.gt_label["timestamps_seconds"])

    @property
    def query(self) -> HDMapQuery:
        return self.hdmap

    def update_current_state(self, frame_idx: int) -> tuple:
        result = self.gt_label["ego_status"][frame_idx]

        cur_x = result['ego_position']['x']
        cur_y = result['ego_position']['y']
        quat = result['ego_orientation']
        cur_yaw = Rotation.from_quat([quat['x'], quat['y'], quat['z'], quat['w']]).as_euler('xyz')[2]

        self._update_current_submap(cur_x, cur_y)

        self.cur_x = -cur_x
        self.cur_y = -cur_y
        self.cur_yaw = -cur_yaw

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

    def generate_mapgt(self, save_mapgt_path: str):
        os.makedirs(os.path.dirname(save_mapgt_path), exist_ok=True)

        with open(save_mapgt_path, 'w') as f:
            for index, data in enumerate(self.gt_label['timestamps_seconds']):
                self.update_current_state(index)
                lanelines, drivableareas = self.get_current_submap()
                f.write(json.dumps(make_mapgt(data, lanelines, drivableareas), separators=(',', ':')))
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

    gt_label_path = os.path.join(folder, 'plannerGt', 'unisceneproto.json')
    hdmap_path = os.path.join(folder, 'pilotGtParser', 'clip_hdmap.json')
    mapgt_path = os.path.join(folder, 'mapGt', 'gt.jsonl')

    viewer = PAPGTViewer(gt_label_path, hdmap_path)
    viewer.generate_mapgt(mapgt_path)
