#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author:
@Date: 2025-03-07 10:35:56
@Desc: 
"""

import os


class SenseautoHDMap:
    map_path = '/opt/senseauto_active/senseauto-map-routes/map/active_map/SH-LG/laneline_map/HDMap.json'
    boundary_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'scenedata/HDMap_SHLG_V643_bounday.geojson')
    mock_hdmap = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'scenedata/HDMap_aidc.json')
    force_target_map = False


delivery_mapping = {
    '商汤地图上海临港.jsonl': SenseautoHDMap.map_path,
}
