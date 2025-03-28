from PIL import Image
import matplotlib.pyplot as plt
import open3d as o3d
import numpy as np

# 读取原始点云
pcd_original = o3d.io.read_point_cloud("/data/e2e/2025_03_17_14_46_57_ply/point_cloud_background.ply")
# 读取扰动后的点云
pcd_perturbed = o3d.io.read_point_cloud("/data/e2e/2025_03_17_14_46_57_ply/perturbed.ply")

# 创建 Open3D 视觉窗口
vis = o3d.visualization.Visualizer()
vis.create_window(visible=False)  # 关闭交互窗口，直接渲染
vis.add_geometry(pcd_original)

# 设置相机视角
ctr = vis.get_view_control()
ctr.set_zoom(0.8)  # 调整缩放
ctr.set_front([0, 0, -1])  # 观察方向
ctr.set_lookat([0, 0, 0])  # 观察中心
ctr.set_up([0, -1, 0])  # 设定上方向

# 渲染并保存原始点云的图片
vis.poll_events()
vis.update_renderer()
vis.capture_screen_image("original.png")
vis.clear_geometries()

# 渲染并保存扰动后的点云
vis.add_geometry(pcd_perturbed)
vis.poll_events()
vis.update_renderer()
vis.capture_screen_image("perturbed.png")

vis.destroy_window()

# 对比显示

fig, axes = plt.subplots(1, 2, figsize=(10, 5))

axes[0].imshow(Image.open("original.png"))
axes[0].set_title("Original Point Cloud")
axes[0].axis("off")

axes[1].imshow(Image.open("perturbed.png"))
axes[1].set_title("Perturbed Point Cloud")
axes[1].axis("off")

plt.show()
