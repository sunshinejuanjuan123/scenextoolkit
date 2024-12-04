from mapxtoolkit.mapparser import HDMap


def fix_tencent_map(path):

    hdmap_path = path
    save_path = hdmap_path

    hdmap = HDMap(hdmap_path)

    for lane in hdmap.lanes.values():
        if len(lane._widths) != lane.center_line.geo_num:
            print(lane._id, len(lane._widths), lane.center_line.geo_num)
            lane._widths = []
            for geo in lane.center_line.geometry:
                lane._widths.append(
                    lane.right_line.distance_to(geo) + lane.left_line.distance_to(geo))

    for junction in hdmap.junctions.values():
        junction._id = junction._id.replace(":", "")

    for road in hdmap.roads.values():
        road._id = road._id.replace(":", "")

    for section in hdmap.sections.values():
        section._id = section._id.replace(":", "")

    for lane in hdmap.lanes.values():
        lane._id = lane._id.replace(":", "")

    for line in hdmap.lines.values():
        line._id = line._id.replace(":", "")

    for road_link in hdmap.road_links.values():
        road_link._id = road_link._id.replace(":", "")

    for section_link in hdmap.section_links.values():
        section_link._id = section_link._id.replace(":", "")

    for lane_link in hdmap.lane_links.values():
        lane_link._id = lane_link._id.replace(":", "")

    for crosswalk in hdmap.crosswalks.values():
        crosswalk._id = crosswalk._id.replace(":", "")

    for stop_line in hdmap.stop_lines.values():
        stop_line._id = stop_line._id.replace(":", "")

    for park_area in hdmap.park_areas.values():
        park_area._id = park_area._id.replace(":", "")

    for obstacle in hdmap.obstacles.values():
        obstacle._id = obstacle._id.replace(":", "")

    for traffic_light in hdmap.traffic_lights.values():
        traffic_light._id = traffic_light._id.replace(":", "")

    for group_traffic_light in hdmap.group_traffic_lights.values():
        group_traffic_light._id = group_traffic_light._id.replace(":", "")

    hdmap.to_dict(save_path)


if __name__ == '__main__':
    fix_tencent_map(
        "/data/pvbconverter_test/openx/20240909130502_20240909130552-ShangHai-T68-071_0/HDMap.json")
