import json
from mapxtoolkit.utils.transform import Transform
from scipy.spatial.transform import Rotation
import numpy as np

with open('/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/test/pvbyaml/uniad_metajson.json', 'r') as f:
    data = json.load(f)

# in WGS84
print(data["meta_info"]["lidar_pose"])

# 用第一帧的llh作为enu的原点
t = Transform(*data["meta_info"]["lidar_pose"][:3])

# 对于每一帧
Translation = np.identity(4)
Translation[:3, :3] = Rotation.from_euler("xyz", data["meta_info"]["lidar_pose"][3:6]).as_matrix()
Translation[:3, 3] = t.LLH2ENU(data["meta_info"]["lidar_pose"][:3])
print(Translation)
