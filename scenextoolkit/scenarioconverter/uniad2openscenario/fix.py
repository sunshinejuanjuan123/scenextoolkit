from mapxtoolkit.mapparser import HDMap

hdmap_path = "/home/SENSETIME/zhangwenbo2/senseauto/WM_Uniad/WM2openx/uniad/openx/A02-548_0/HDMap_repair.json"
save_path = hdmap_path.replace('_repair.json', '_repairv2.json')

hdmap = HDMap(hdmap_path)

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