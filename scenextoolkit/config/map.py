import os
import scenextoolkit


class SenseautoHDMap:
    map_path = '/opt/senseauto_active/senseauto-map-routes/map/active_map/SH-LG/laneline_map/HDMap.json'
    boundary_path = os.path.join(os.path.dirname(os.path.dirname(scenextoolkit.__file__)),
                                 'test/data/HDMap_SHLG_V643_bounday.geojson')
    force_target_map = False


delivery_mapping = {
    '商汤地图上海临港.jsonl': '/opt/senseauto_active/senseauto-map-routes/map/active_map/SH-LG/laneline_map/HDMap.json',
}
