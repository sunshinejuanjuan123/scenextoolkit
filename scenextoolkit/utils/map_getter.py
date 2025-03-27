import json
import os
import sys
import csv
import multiprocessing
import shutil

from scenextoolkit.config.map import SenseautoHDMap
from mapxtoolkit.utils.coordinate_correction import wgs2gcj
from mapxtoolkit.mapquery.strtreeimpl import GeometrySTRtreeQuery
from mapxtoolkit.utils.transform import Transform
from mapxtoolkit.mapeditor import SenseAutoEditor

from mapxtoolkit.mapparser import HDMap
from mapxtoolkit.config.common import config


def get_csv_boundary(input_csv, to_GCJ=False):
    """
    Converts a CSV file to a GeoJSON format.

    Args:
        input_csv (str): Path to the input CSV file.
        output_geojson (str): Path to the output GeoJSON file.
    """
    lon_min = 180
    lon_max = 0
    lat_min = 90
    lat_max = 0

    with open(input_csv, 'r', encoding='utf-8') as csvfile:
        reader = csv.DictReader(csvfile)

        for row in reader:
            # Extract necessary fields and convert to float
            latitude = float(row["lat(deg)"])
            longitude = float(row["log(deg)"])
            if to_GCJ:
                longitude, latitude = wgs2gcj(longitude, latitude)

            lon_min = min(longitude, lon_min)
            lon_max = max(longitude, lon_max)
            lat_min = min(latitude, lat_min)
            lat_max = max(latitude, lat_max)

    return lon_min, lat_min, lon_max, lat_max


def get_tencent_hdmap(lon_min, lat_min, lon_max, lat_max, lon_offset=0.002, lat_offset=0.002, dst_path="/data/clip_hdmap.json"):
    enu_orgcoord = (lon_min + lon_max) / 2, (lat_min + lat_max) / 2
    rect_geocoords = lon_min - lon_offset, lat_min - lat_offset, lon_max + lon_offset, lat_max + lat_offset

    folder_path = os.path.dirname(dst_path)

    # 生成命令
    basic_cmd = "cd /work; timeout 5m python genMap.py -enu_orgcoord {} -rect_geocoords {} -sim_interp=true -id_mapping=true; cd -".\
        format(','.join([str(i) for i in enu_orgcoord]), ','.join([str(i) for i in rect_geocoords]))

    # docker run模式
    post_cmd_for_docker_run = basic_cmd + " && cp /work/hdmap.json /data/ && chmod 777 /data/hdmap.json && mv /data/hdmap.json /data/{}".\
        format(f'{os.path.basename(dst_path)}')

    docker_cmd = 'docker run -it --rm -v {}:/data registry.sensetime.com/sensev2x/hdmap-gen:3e712417 bash -c "{}" '.format(folder_path, post_cmd_for_docker_run)

    # dockdr 内模式
    post_cmd_in_docker = basic_cmd + " ; mv /work/hdmap.json {}".format(dst_path)

    # 简单判别是否在腾讯地图容器
    if os.path.exists("/work/genMap.py"):
        return post_cmd_in_docker

    return docker_cmd


def get_tencent_hdmap_from_csv(input_csv, dst_path):
    lon_min, lat_min, lon_max, lat_max = get_csv_boundary(input_csv, True)
    os.system(get_tencent_hdmap(lon_min, lat_min, lon_max, lat_max, dst_path=dst_path))


class HDMapBoundaryChecker:

    def __init__(self, boundary_path: str) -> None:

        with open(boundary_path, 'r') as f:
            boundary_features = json.load(f)['features']

        boundaries = {str(i): f['geometry']['coordinates'] for i, f in enumerate(boundary_features) if f['properties']['type'] == 'boundary'}
        holes = {str(i): f['geometry']['coordinates'] for i, f in enumerate(boundary_features) if f['properties']['type'] == 'hole'}

        self.boundary_tree = GeometrySTRtreeQuery(boundaries, geometry_type='Polygon')
        self.hole_tree = GeometrySTRtreeQuery(holes, geometry_type='Polygon')

    def is_point_in_boundary(self, point: tuple) -> tuple:
        b = self.boundary_tree.get_current_geometry_ids(point)
        if len(b) == 0:
            return False

        h = self.hole_tree.get_current_geometry_ids(point)
        if len(h) > 0:
            return False

        return True


def is_in_sensetime_hdmap_boundary(input_csv):

    with open(input_csv, 'r', encoding='utf-8') as csvfile:
        reader = csv.DictReader(csvfile)

        for row in reader:
            # Extract necessary fields and convert to float
            latitude = float(row["lat(deg)"])
            longitude = float(row["log(deg)"])
            longitude, latitude = wgs2gcj(longitude, latitude)
            if is_in_sensetime_hdmap_boundary.checker.is_point_in_boundary((longitude, latitude)):
                return True
    return False


# input&map in WGS84
is_in_sensetime_hdmap_boundary.checker = HDMapBoundaryChecker(SenseautoHDMap.boundary_path)


def get_sensetime_hdmap(input_csv, lon_offset=0.002, lat_offset=0.002, dst_path="/data/clip_hdmap.json"):

    lon_min, lat_min, lon_max, lat_max = get_csv_boundary(input_csv, False)

    t = Transform()

    hdmap = SenseAutoEditor(SenseautoHDMap.map_path)

    llh_list = [lon_min - lon_offset, lat_min - lat_offset, lon_max + lon_offset, lat_max + lat_offset]
    enu_list = t.LLH2ENU([llh_list[0], llh_list[1]])[:2] + t.LLH2ENU([llh_list[2], llh_list[3]])[:2]
    enu_list = [enu_list[0], enu_list[2], enu_list[1], enu_list[3]]

    hdmap.select(enu_list)
    hdmap.to_dict(dst_path)


# def hdmap_tencent_to_sensetime(input_hdmap):

#     with hdmap_tencent_to_sensetime._lock:
#         hdmap = HDMap(input_hdmap)
#         os.rename(input_hdmap, input_hdmap.replace('clip_hdmap.json', 'tencent_hdmap.json'))
#         hdmap.init_transformer()
#         tf = hdmap.tranform

#         def conv(xyz: tuple) -> tuple:
#             return tf.LLH2ENU(tf.GCJ2WGS(tf.ENU2LLH(xyz)))

#         for junction in hdmap.junctions.values():
#             junction.copy_geometry_to_boundaries()

#         config.GLOBAL_TRANSFORM_FUNC = conv

#         hdmap.to_dict(input_hdmap, revise_data=True)

#         config.GLOBAL_TRANSFORM_FUNC = None


# hdmap_tencent_to_sensetime._lock = multiprocessing.RLock()

def hdmap_tencent_to_sensetime(input_hdmap):

    def load_json(hdmap_path: str) -> dict:
        with open(hdmap_path, "r") as file:
            data = json.load(file)
        return data

    def save_json(data: dict, hdmap_path: str) -> dict:
        with open(hdmap_path, 'w') as f:
            json.dump(data, f, separators=(',', ':'))

    def get_transform(map_data: dict) -> Transform:
        origin = map_data['value0']['header']['origin']

        return Transform(origin_lon=origin['lon'],
                         origin_lat=origin['lat'],
                         origin_height=origin.get('height', 0))

    def prepare_point(point: dict, tf: Transform):
        """
        处理包含 x 和 y 的点的字典。
        :param point: 包含键 'x' 和 'y' 的字典
        """
        x, y, z = tf.LLH2ENU(tf.GCJ2WGS(tf.ENU2LLH([point['x'], point['y'], point.get('z', 0)])))
        point.update({"x": x, "y": y, "z": z})

    def process_nested(data, tf: Transform):
        """
        递归处理嵌套的 JSON 数据。
        :param data: 输入的 JSON 数据，可以是字典、列表或其他类型。
        """
        if isinstance(data, dict):
            if "x" in data and "y" in data and len(data) <= 3:
                prepare_point(data, tf)
            else:
                for key, value in data.items():
                    process_nested(value, tf)

        elif isinstance(data, list):
            for item in data:
                process_nested(item, tf)

    def main(map_path: str, save_path: str = None):
        map_data = load_json(map_path)
        tf = get_transform(map_data)
        process_nested(map_data, tf)

        if save_path is None:
            save_path = map_path.replace(".json", ".tmp.conv.json")
        save_json(map_data, save_path)

    shutil.copyfile(input_hdmap, input_hdmap.replace('clip_hdmap.json', 'tencent_hdmap.json'))
    main(input_hdmap, input_hdmap)
