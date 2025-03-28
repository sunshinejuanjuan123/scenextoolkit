import numpy as np
from plyfile import PlyData, PlyElement
import random
from scipy.spatial.transform import Rotation as R

# 读取 PLY 文件
ply_path = "/data/e2e/2025_03_17_14_46_57_ply/opt_2_30000/point_cloud_background.ply"
save_path = "/data/e2e/2025_03_17_14_46_57_ply/opt_2_30000/point_cloud_background_100_30.ply"
ply = PlyData.read(ply_path)

percent = 100
angle = 30

# 获取顶点数据
vertex_data = ply["vertex"].data

# 选择 **随机点**
num_points = len(vertex_data)
num_samples = int(num_points * percent / 100)  # 100% 点进行扰动
random_indices = random.sample(range(num_points), num_samples)

print(num_points)

# 遍历随机点，进行旋转扰动
for idx in random_indices:
    # 获取原始旋转四元数
    q_orig = np.array([
        vertex_data["rot_0"][idx],
        vertex_data["rot_1"][idx],
        vertex_data["rot_2"][idx],
        vertex_data["rot_3"][idx]
    ])

    # 生成随机旋转轴 (x, y, z)
    axis = np.random.randn(3)  # 生成 [-1,1] 之间的随机值
    axis /= np.linalg.norm(axis)  # 归一化为单位向量

    # 生成随机旋转角度（±10°）
    angle = np.random.uniform(-angle, angle)  # 随机旋转角度（单位：度）

    # 计算新的旋转四元数
    q_rot = R.from_rotvec(np.radians(angle) * axis).as_quat()  # 轴角转四元数

    # 组合原四元数与新四元数（四元数乘法）
    q_new = R.from_quat(q_orig) * R.from_quat(q_rot)
    q_new = q_new.as_quat()  # 转为四元数格式

    # 更新 PLY 数据
    vertex_data["rot_0"][idx] = q_new[0]
    vertex_data["rot_1"][idx] = q_new[1]
    vertex_data["rot_2"][idx] = q_new[2]
    vertex_data["rot_3"][idx] = q_new[3]

# 保存修改后的 PLY 文件
ply.write(open(save_path, "wb"))
