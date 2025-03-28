import numpy as np
from plyfile import PlyData, PlyElement
import random
from scipy.spatial.transform import Rotation as R


class PointCloudPerturbation:
    def __init__(self, ply_path, save_path, percent=100):
        """
        初始化 PLY 处理类
        :param ply_path: 输入 PLY 文件路径
        :param save_path: 输出 PLY 文件路径
        :param percent: 选择扰动的点的比例（0-100%）
        """
        self.ply_path = ply_path
        self.save_path = save_path
        self.percent = percent

        # 读取 PLY 数据
        self.ply = PlyData.read(self.ply_path)
        self.vertex_data = self.ply["vertex"].data

        self.num_points = len(self.vertex_data)
        self.num_samples = int(self.num_points * self.percent / 100)

        # 选择随机点
        self.random_indices = random.sample(range(self.num_points), self.num_samples)

    def perturb_rotation(self, max_angle=30):
        """
        对点云的旋转进行扰动
        :param max_angle: 最大旋转角度（度）
        """
        for idx in self.random_indices:
            # 获取当前点的旋转四元数
            q_orig = np.array([
                self.vertex_data["rot_0"][idx],
                self.vertex_data["rot_1"][idx],
                self.vertex_data["rot_2"][idx],
                self.vertex_data["rot_3"][idx]
            ])

            # 生成随机旋转轴
            axis = np.random.randn(3)
            axis /= np.linalg.norm(axis)  # 单位化

            # 生成随机旋转角度
            angle = np.random.uniform(-max_angle, max_angle)  # 角度范围
            q_rot = R.from_rotvec(np.radians(angle) * axis).as_quat()

            # 组合旋转
            q_new = R.from_quat(q_orig) * R.from_quat(q_rot)
            q_new = q_new.as_quat()

            # 更新 PLY 数据
            self.vertex_data["rot_0"][idx] = q_new[0]
            self.vertex_data["rot_1"][idx] = q_new[1]
            self.vertex_data["rot_2"][idx] = q_new[2]
            self.vertex_data["rot_3"][idx] = q_new[3]

    def perturb_position(self, scale=0.01):
        """
        对点的位置进行扰动
        :param scale: 扰动的标准差
        """
        perturbation = np.random.normal(loc=0.0, scale=scale, size=(self.num_samples, 3))

        for i, idx in enumerate(self.random_indices):
            self.vertex_data["x"][idx] += perturbation[i, 0]
            self.vertex_data["y"][idx] += perturbation[i, 1]
            self.vertex_data["z"][idx] += perturbation[i, 2]

    def perturb_color(self, scale=0.05):
        """
        对点的颜色进行扰动
        :param scale: 扰动的标准差
        """
        color_noise = np.random.normal(loc=0.0, scale=scale, size=(self.num_samples, 3))

        for i, idx in enumerate(self.random_indices):
            self.vertex_data["f_dc_0"][idx] += color_noise[i, 0]
            self.vertex_data["f_dc_1"][idx] += color_noise[i, 1]
            self.vertex_data["f_dc_2"][idx] += color_noise[i, 2]

    def perturb_opacity(self, scale=0.2):
        """
        对点的透明度进行扰动
        :param scale: 扰动幅度
        """
        opacity_factor = np.random.uniform(1 - scale, 1 + scale, size=self.num_samples)

        for i, idx in enumerate(self.random_indices):
            self.vertex_data["opacity"][idx] *= opacity_factor[i]

    def perturb_scale(self, scale_factor=0.1):
        """
        对点的尺度进行扰动
        :param scale_factor: 扰动幅度
        """
        scale_change = np.random.uniform(1 - scale_factor, 1 + scale_factor, size=(self.num_samples, 3))

        for i, idx in enumerate(self.random_indices):
            self.vertex_data["scale_0"][idx] *= scale_change[i, 0]
            self.vertex_data["scale_1"][idx] *= scale_change[i, 1]
            self.vertex_data["scale_2"][idx] *= scale_change[i, 2]

    def perturb_normals(self, noise_level=0.1):
        """
        扰动法向量
        :param noise_level: 控制扰动幅度（建议 0.05 ~ 0.2）
        """
        for idx in self.random_indices:
            # 读取原始法向量
            normal = np.array([
                self.vertex_data["nx"][idx],
                self.vertex_data["ny"][idx],
                self.vertex_data["nz"][idx]
            ])

            # 生成一个随机扰动向量
            perturbation = np.random.normal(loc=0.0, scale=noise_level, size=3)

            # 叠加扰动并归一化
            new_normal = normal + perturbation
            new_normal /= np.linalg.norm(new_normal)  # 归一化为单位向量

            # 更新法向量
            self.vertex_data["nx"][idx] = new_normal[0]
            self.vertex_data["ny"][idx] = new_normal[1]
            self.vertex_data["nz"][idx] = new_normal[2]

    def save(self):
        """
        保存修改后的 PLY 文件
        """
        self.ply.write(open(self.save_path, "wb"))


if __name__ == "__main__":
    ply_path = "/data/e2e/2025_03_17_14_46_57_ply/opt_2_30000/point_cloud_background.ply"
    save_path = "/data/e2e/2025_03_17_14_46_57_ply/opt_2_30000/point_cloud_background_010per_pos.01_rot180.ply"

    perturbator = PointCloudPerturbation(ply_path, save_path, percent=10)

    # 选择想要的扰动方法
    perturbator.perturb_rotation(max_angle=180)
    perturbator.perturb_position(scale=0.01)
    # perturbator.perturb_color(scale=0.05)
    # perturbator.perturb_opacity(scale=0.2)
    # perturbator.perturb_scale(scale_factor=0.1)
    # perturbator.perturb_normals(0.1)

    perturbator.save()
