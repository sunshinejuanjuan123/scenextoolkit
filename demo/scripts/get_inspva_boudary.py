#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 
@Desc: 
"""

import os
import sys
import csv
import json

from mapxtoolkit.utils.coordinate_correction import wgs2gcj


def get_csv_boundary(input_csv):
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
            longitude, latitude = wgs2gcj(longitude, latitude)

            lon_min = min(longitude, lon_min)
            lon_max = max(longitude, lon_max)
            lat_min = min(latitude, lat_min)
            lat_max = max(latitude, lat_max)

    return lon_min, lat_min, lon_max, lat_max


def get_tencent_hdmap(lon_min, lat_min, lon_max, lat_max, lon_offset=0.001, lat_offset=0.001):
    enu_orgcoord = (lon_min + lon_max) / 2, (lat_min + lat_max) / 2
    rect_geocoords = lon_min - lon_offset, lat_min - lat_offset, lon_max + lon_offset, lat_max + lat_offset

    cmd = 'docker run -it --rm -v `pwd`:/data registry.sensetime.com/senseauto-ci-image/hdmap-gen:2abb2838 bash -c "python genMap.py -enu_orgcoord {} -rect_geocoords {} && cp hdmap.json /data/"'.format(
        ','.join([str(i) for i in enu_orgcoord]),
        ','.join([str(i) for i in rect_geocoords]),
    )

    print(cmd)
    return cmd


if __name__ == '__main__':
    if len(sys.argv) >= 2:
        input_csv = sys.argv[1]
    else:
        input_csv = "/data/pvbconverter_test/openx/step_00000004_rank_00_b0_originalinfo_0/bynav_inspva.csv"  # Path to your CSV file

    basedir = os.path.dirname(input_csv)

    lon_min, lat_min, lon_max, lat_max = get_csv_boundary(input_csv)
    cmd = get_tencent_hdmap(lon_min, lat_min, lon_max, lat_max)

    os.system(f"cd {basedir}")
    os.system(cmd)
