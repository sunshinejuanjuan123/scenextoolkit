#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author:
@Date:
@Desc:
"""

import re
import sys
from PySide2.QtWidgets import QApplication, QMainWindow, QMessageBox, QVBoxLayout, QWidget, QHBoxLayout, QFileDialog
from PySide2.QtCore import *
from PySide2 import QtCore, QtWidgets, QtGui
import os
import json
import multiprocessing as mp
from tqdm import tqdm

from PIL.ImageQt import toqimage
from PIL import Image

import pandas as pd

try:
    from qt_material import apply_stylesheet
    QT_MATERIAL = True
except ImportError:
    QT_MATERIAL = False

from simcipy.utils import ColorPrint
from simcigui.main import PySide2Player, MyWindow
import simcipy
import math

from scenextoolkit.sceneviewer.gui_assets.mil_hmi import Ui_MainWindow
from scenextoolkit.utils.miner import generate_e2e_uniscene
from scenextoolkit.scenequery.elements import SensorFrames, Cameras

CAM_NAMES = ['center_camera_fov30', 'right_front_camera', 'left_front_camera', 'rear_camera',
             'left_rear_camera', 'right_rear_camera', 'center_camera_fov120', ]


# ANSI 颜色映射表
ANSI_COLOR_MAP = {
    "30": "black",
    "31": "red",
    "32": "green",
    "33": "yellow",
    "34": "blue",
    "35": "magenta",
    "36": "cyan",
    "37": "white",
    "90": "gray"
}


def onStop(self, ):
    if self.env.isAnyEnd():
        self.env.onAllStop()
        msg_box = QtWidgets.QMessageBox()
        msg = self.env.getAllEndInfoString()
        ColorPrint.info(msg)
        msg_box.setText(msg)
        msg_box.setWindowTitle("Simulation EndInfo")
        msg_box.exec_()
        self.env.writeAllEndInfoString(self.output_path)
        self.env.generateSimulatorReport()
        python = sys.executable
        os.execl(python, python, *sys.argv)


PySide2Player.onStop = onStop


def ansi_to_html(text: str):
    """将 ANSI 颜色代码转换为 HTML 颜色标签"""
    # 匹配 ANSI 颜色代码，如 \x1b[34m
    ansi_escape = re.compile(r'\x1b\[(\d+)m')

    def replace_color(match):
        code = match.group(1)
        color = ANSI_COLOR_MAP.get(code, "white")  # 默认黑色
        return f'<span style="color:{color};">'

    # 1. 替换 ANSI 颜色代码为 HTML `<span>` 标签
    text = ansi_escape.sub(replace_color, text)

    # 2. 关闭颜色 `<span>`（ANSI 的 `\x1b[0m` 代表重置颜色）
    text = text.replace("\x1b[0m", "</span>")

    return text


class Captured(object):

    def __init__(self, parent=None) -> None:
        self.parent = parent
        self.terminal = sys.stdout

    def write(self, line):
        self.terminal.write(line)
        self.parent.TextBrowserConsoleOutput.append(ansi_to_html(line))

    def flush(self):
        pass


class ImageLoader(QThread):
    def __init__(self, parent=None, current_case_root=None):
        # 不可以向QThread中connect对象的构造函数传递parent对象
        self.current_case_root = current_case_root
        self.replay_imgs = {}
        self.img_mapping = {}
        super(ImageLoader, self).__init__(parent)

    def run(self):
        # replay_path = os.path.join(self.current_case_root, "pvbGt", "cameras")
        uniscene_proto_file = os.path.join(self.current_case_root, "plannerGt/unisceneproto.json")
        with open(uniscene_proto_file, "r") as f:
            uniscene_proto = json.load(f)

        img_list = []
        self.img_mapping = {}

        sensor_frames = SensorFrames.from_proto_info(uniscene_proto["sensor_frames"])
        cameras = Cameras.from_proto_info(uniscene_proto["cameras"])

        for interval, timestamp in enumerate(sensor_frames.timestamps):
            for cam in cameras.get_cameras():
                if not cam.name in CAM_NAMES:
                    continue
                if not interval in self.replay_imgs:
                    self.replay_imgs[interval] = {}
                img_path = os.path.join(self.current_case_root, sensor_frames.get_image_by_id_and_timestamp(cam.id, timestamp))
                self.replay_imgs[interval][cam.name] = img_path
                img_list.append(img_path)

        pool = mp.Pool()
        for res in tqdm(pool.imap_unordered(MyMainWindow.load_img, img_list),
                        total=len(img_list), desc='Processing imgs'):
            path, img = res
            qimg = toqimage(img)
            self.img_mapping[path] = QtGui.QPixmap.fromImage(qimg).scaledToWidth(250)
        pool.close()


class MyMainWindow(QMainWindow, Ui_MainWindow):
    """
    主窗口，主进程
    """

    def __init__(self, app, subwindow=None, parent=None):
        super(MyMainWindow, self).__init__(parent)
        if QT_MATERIAL:
            apply_stylesheet(app, theme='dark_teal.xml')
        self.app = app
        self.setupUi(self)  # 进行初始化
        self.BtnPlay.clicked.connect(self.start_player_app)  # 上传
        self.BtnSelectCase.clicked.connect(self.get_logcase_path)

        self.current_case = "select case root ..."
        self.TextBrowserCurrentCase.setText(self.current_case)
        self.TextBrowserConsoleOutput.FontSize = 5

        self.writer = Captured(self)
        sys.stdout = self.writer

        self.running = False
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.onProc)
        self.timer.start(10)

        self.replay_imgs = {}
        self.control_dict = None
        self.intervals = []
        self.count = 0
        self.argv = sys.argv

        self.save_hmi_path: str = None

    def onProc(self):
        if self.running:
            t = int(simcipy.runtime.getSimTimeS() * 10)
            if t > self.control_len:
                return
            if not t in self.intervals:
                self.intervals.append(t)
                self.set_imgs(t)
                self.set_lcd(str(t))

    def set_imgs(self, interval):
        for cam_name in CAM_NAMES:
            qlabel = getattr(self, cam_name)
            if hasattr(self, "img_loader"):
                qlabel.setPixmap(self.img_loader.img_mapping[self.img_loader.replay_imgs[interval][cam_name]])
            else:
                qlabel.setPixmap(self.img_mapping[self.replay_imgs[interval][cam_name]])
            # qpainter = QtGui.QPainter(self.centralwidget)
            # qpainter.drawImage(qlabel.rect(), self.img_mapping[self.replay_imgs[interval][cam_name]])
        screenshot = self.grab()
        if self.save_hmi_path is not None:
            screenshot.save(os.path.join(self.save_hmi_path, f"{self.count:05d}.png"))
        self.count += 1

    def set_lcd(self, interval):
        # ego_velocity = math.hypot(self.control_dict[int(interval)]["speed_x"], self.control_dict[int(interval)]["speed_y"])
        ego_velocity = math.hypot(self.control_dict[int(interval)]["x"] - self.control_dict[max(0, int(interval) - 1)]["x"],
                                  self.control_dict[int(interval)]["y"] - self.control_dict[max(0, int(interval) - 1)]["y"]) / 0.1
        yaw = self.control_dict[int(interval)]["yaw"]
        simcipy.actor.mobile.set(0, "VEHICLE", "", "ego",
                                 position=simcipy.Point3d(self.control_dict[int(interval)]["x"], self.control_dict[int(interval)]["y"], 0),
                                 velocity=simcipy.Point3d(ego_velocity * math.cos(yaw), ego_velocity * math.sin(yaw), 0),
                                 shape=simcipy.Point3d(4.933, 1.864, 1.48), centroid_offset=simcipy.Point3d(4.933 / 2, 1.864 / 2, 0),
                                 roll_pitch_yaw=simcipy.Point3d(0, 0, yaw))
        # self.LCDThrottle.display(int(self.control_dict[interval][0] * 100))
        # self.LCDSteer.display(int(self.control_dict[interval][1] * 180))
        # self.LCDBrake.display(int(self.control_dict[interval][2] * 100))
        self.LCDSpeed.display(math.hypot(self.control_dict[int(interval)]["speed_x"], self.control_dict[int(interval)]["speed_y"]) * 3.6)
        if int(interval) > 1:
            self.LCDYawrate.display((self.control_dict[int(interval)]["yaw"] - self.control_dict[int(interval) - 1]["yaw"]) / 0.1)
        else:
            self.LCDYawrate.display(0)

    def load_control(self):
        # self.control_pd = pd.read_csv(os.path.join(self.current_case, "ego_df.csv"))
        # self.control_dict = json.load(open(os.path.join(self.current_case, "control.json")))
        self.control_dict = json.load(open(os.path.join(self.current_case, "ego_trajectory.json")))["tracks"]
        self.control_len = len(self.control_dict)

    @staticmethod
    def load_img(path):
        return (path, Image.open(path))

    def load_imgs(self):
        replay_path = os.path.join(self.current_case_root, "pvbGt", "cameras")

        img_list = []
        self.img_mapping = {}

        for cam_name in CAM_NAMES:
            for interval, file_name in enumerate(sorted(os.listdir(os.path.join(replay_path, cam_name)))):
                if not file_name.endswith(".jpg"):
                    continue
                if not interval in self.replay_imgs:
                    self.replay_imgs[interval] = {}
                if not cam_name in self.replay_imgs[interval]:
                    self.replay_imgs[interval][cam_name] = os.path.join(replay_path, cam_name, file_name)
                    img_list.append(os.path.join(replay_path, cam_name, file_name))

        pool = mp.Pool(16)
        for res in tqdm(pool.imap_unordered(self.load_img, img_list),
                        total=len(img_list), desc='Processing imgs'):
            path, img = res
            qimg = toqimage(img)
            self.img_mapping[path] = QtGui.QPixmap.fromImage(qimg).scaledToWidth(250)
        pool.close()

    def load_imgs_thread(self):
        self.img_loader_thread = QThread()
        self.img_loader = ImageLoader(current_case_root=self.current_case_root)
        self.img_loader.moveToThread(self.img_loader_thread)
        self.img_loader_thread.started.connect(self.img_loader.run)
        self.img_loader_thread.start()

    def get_logcase_path(self):
        fileName = QFileDialog.getExistingDirectory(self, "QFileDialog.getOpenFileName()", ".", QFileDialog.ShowDirsOnly)
        generate_e2e_uniscene(fileName) if self.check_openx_need_update(fileName) else None
        if fileName:
            self.TextBrowserCurrentCase.setText(fileName)
            self.current_case_root = fileName
            self.current_case = os.path.join(fileName, "simOpenx")

    # 运行simulator仿真并播放
    def start_player_app(self):

        # self.load_imgs()
        self.load_imgs_thread()
        self.load_control()

        hdmap = os.path.join(self.current_case_root, "pilotGtParser", "clip_hdmap.json")
        default_args = ['--openxfile', self.current_case,
                        '--egotype', 'CONST_SPEED',
                        '--mapfile', hdmap,
                        "--detectorminfailurelevel", "3"]

        sys.argv = self.argv + default_args

        from simentry.bin._arg_parser import sim_args_config
        from simentry.bin._sim_env import env
        from simentry.bin._arg_config import MapType

        env._step_hooks.pop("EgoConstSpeed")

        env.onAllInit()
        self.player = PySide2Player(env=env, gui_fps=sim_args_config.guifps, win_height=800, win_width=800, scale_factor=4, speed_factor=sim_args_config.guispeed,
                                    is_view_rotate=sim_args_config.guiegorotate, mapdrawer_always_update=sim_args_config.maptype in {MapType.LOCAL, MapType.OPENX_LOCAL}, output_path=sim_args_config.output, app=self.app)
        self.running = True
        self.player.app = None
        self.sub_window = self.player.window
        self.sub_window.setParent(self.centralwidget)
        self.sub_window.setGeometry(280, 20, 720, 463)
        self.sub_window.show()

    def check_openx_need_update(self, uniscene_root):
        if uniscene_root is None:
            return False
        proto_time = os.path.getmtime(os.path.join(uniscene_root, "plannerGt/unisceneproto.json"))
        if not os.path.exists(os.path.join(uniscene_root, "simOpenx/agent_list.json")):
            openx_time = -1
        else:
            openx_time = os.path.getmtime(os.path.join(uniscene_root, "simOpenx/agent_list.json"))
        return proto_time > openx_time


def main():

    if len(sys.argv) >= 2:
        fileName = sys.argv[1]
        sys.argv = sys.argv[:1]
        app = QApplication(sys.argv)
        my_mainwindow = MyMainWindow(app)

        # ========== --save-hmi ==========
        if os.getenv("SCENEX_SAVE_HMI") == "true":
            hmi_path = os.path.join(fileName, 'hmi/frame')
            if os.path.exists(hmi_path):
                os.system(f"rm -rf {hmi_path}")
            os.system(f"mkdir -p {hmi_path}")
            my_mainwindow.save_hmi_path = hmi_path
        # ========== ========== ==========

        my_mainwindow.show()  # 这里只是显示了主窗口
        print(sys.argv)
        generate_e2e_uniscene(fileName) if my_mainwindow.check_openx_need_update(fileName) else None
        if fileName:
            my_mainwindow.TextBrowserCurrentCase.setText(fileName)
            my_mainwindow.current_case_root = fileName
            my_mainwindow.current_case = os.path.join(fileName, "simOpenx")
        from PySide2.QtTest import QTest
        QTest.mouseClick(my_mainwindow.BtnPlay, Qt.LeftButton)
    else:
        app = QApplication(sys.argv)
        my_mainwindow = MyMainWindow(app)
        my_mainwindow.show()  # 这里只是显示了主窗口

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
