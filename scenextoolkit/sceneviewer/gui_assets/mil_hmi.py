# -*- coding: utf-8 -*-

################################################################################
## Form generated from reading UI file 'mil_hmi.ui'
##
## Created by: Qt User Interface Compiler version 5.15.2
##
## WARNING! All changes made in this file will be lost when recompiling UI file!
################################################################################

from PySide2.QtCore import *
from PySide2.QtGui import *
from PySide2.QtWidgets import *


class Ui_MainWindow(object):
    def setupUi(self, MainWindow):
        if not MainWindow.objectName():
            MainWindow.setObjectName(u"MainWindow")
        MainWindow.resize(1280, 720)
        sizePolicy = QSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
        sizePolicy.setHorizontalStretch(0)
        sizePolicy.setVerticalStretch(0)
        sizePolicy.setHeightForWidth(MainWindow.sizePolicy().hasHeightForWidth())
        MainWindow.setSizePolicy(sizePolicy)
        MainWindow.setMinimumSize(QSize(1280, 720))
        MainWindow.setMaximumSize(QSize(1280, 720))
        font = QFont()
        font.setUnderline(False)
        MainWindow.setFont(font)
        self.centralwidget = QWidget(MainWindow)
        self.centralwidget.setObjectName(u"centralwidget")
        self.TextBrowserConsoleOutput = QTextBrowser(self.centralwidget)
        self.TextBrowserConsoleOutput.setObjectName(u"TextBrowserConsoleOutput")
        self.TextBrowserConsoleOutput.setGeometry(QRect(10, 250, 251, 231))
        font1 = QFont()
        font1.setPointSize(11)
        font1.setUnderline(False)
        self.TextBrowserConsoleOutput.setFont(font1)
        self.LabelConsoleOutput = QLabel(self.centralwidget)
        self.LabelConsoleOutput.setObjectName(u"LabelConsoleOutput")
        self.LabelConsoleOutput.setGeometry(QRect(10, 220, 241, 21))
        self.BtnSelectCase = QPushButton(self.centralwidget)
        self.BtnSelectCase.setObjectName(u"BtnSelectCase")
        self.BtnSelectCase.setGeometry(QRect(18, 20, 91, 25))
        self.BtnPlay = QPushButton(self.centralwidget)
        self.BtnPlay.setObjectName(u"BtnPlay")
        self.BtnPlay.setGeometry(QRect(130, 20, 91, 25))
        self.LabelCurrentCase = QLabel(self.centralwidget)
        self.LabelCurrentCase.setObjectName(u"LabelCurrentCase")
        self.LabelCurrentCase.setGeometry(QRect(10, 70, 201, 21))
        self.TextBrowserCurrentCase = QTextBrowser(self.centralwidget)
        self.TextBrowserCurrentCase.setObjectName(u"TextBrowserCurrentCase")
        self.TextBrowserCurrentCase.setGeometry(QRect(10, 100, 251, 111))
        self.layoutWidget = QWidget(self.centralwidget)
        self.layoutWidget.setObjectName(u"layoutWidget")
        self.layoutWidget.setGeometry(QRect(1020, 30, 251, 81))
        self.gridLayout_3 = QGridLayout(self.layoutWidget)
        self.gridLayout_3.setObjectName(u"gridLayout_3")
        self.gridLayout_3.setContentsMargins(0, 0, 0, 0)
        self.LCDYawrate = QLCDNumber(self.layoutWidget)
        self.LCDYawrate.setObjectName(u"LCDYawrate")
        self.LCDYawrate.setSmallDecimalPoint(True)
        self.LCDYawrate.setDigitCount(4)
        self.LCDYawrate.setDigitCount(4)

        self.gridLayout_3.addWidget(self.LCDYawrate, 1, 1, 1, 1)

        self.LCDSpeed = QLCDNumber(self.layoutWidget)
        self.LCDSpeed.setObjectName(u"LCDSpeed")
        self.LCDSpeed.setSmallDecimalPoint(True)
        self.LCDSpeed.setDigitCount(4)
        self.LCDSpeed.setDigitCount(4)
        self.LCDSpeed.setSegmentStyle(QLCDNumber.Filled)

        self.gridLayout_3.addWidget(self.LCDSpeed, 1, 0, 1, 1)

        self.label_8 = QLabel(self.layoutWidget)
        self.label_8.setObjectName(u"label_8")
        sizePolicy1 = QSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        sizePolicy1.setHorizontalStretch(0)
        sizePolicy1.setVerticalStretch(0)
        sizePolicy1.setHeightForWidth(self.label_8.sizePolicy().hasHeightForWidth())
        self.label_8.setSizePolicy(sizePolicy1)
        self.label_8.setMinimumSize(QSize(0, 21))
        self.label_8.setAlignment(Qt.AlignCenter)

        self.gridLayout_3.addWidget(self.label_8, 0, 0, 1, 1)

        self.label_10 = QLabel(self.layoutWidget)
        self.label_10.setObjectName(u"label_10")
        sizePolicy1.setHeightForWidth(self.label_10.sizePolicy().hasHeightForWidth())
        self.label_10.setSizePolicy(sizePolicy1)
        self.label_10.setMinimumSize(QSize(0, 21))
        self.label_10.setAlignment(Qt.AlignCenter)

        self.gridLayout_3.addWidget(self.label_10, 0, 1, 1, 1)

        self.layoutWidget1 = QWidget(self.centralwidget)
        self.layoutWidget1.setObjectName(u"layoutWidget1")
        self.layoutWidget1.setGeometry(QRect(1, 151, 1276, 503))
        self.gridLayout = QGridLayout(self.layoutWidget1)
        self.gridLayout.setObjectName(u"gridLayout")
        self.gridLayout.setContentsMargins(0, 0, 0, 0)
        self.label_4 = QLabel(self.layoutWidget1)
        self.label_4.setObjectName(u"label_4")
        self.label_4.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.label_4, 0, 4, 1, 1)

        self.center_camera_fov30 = QLabel(self.layoutWidget1)
        self.center_camera_fov30.setObjectName(u"center_camera_fov30")
        self.center_camera_fov30.setMinimumSize(QSize(250, 140))
        self.center_camera_fov30.setMaximumSize(QSize(250, 140))
        self.center_camera_fov30.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.center_camera_fov30, 1, 4, 1, 1)

        self.label_6 = QLabel(self.layoutWidget1)
        self.label_6.setObjectName(u"label_6")
        self.label_6.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.label_6, 2, 4, 1, 1)

        self.rear_camera = QLabel(self.layoutWidget1)
        self.rear_camera.setObjectName(u"rear_camera")
        self.rear_camera.setMinimumSize(QSize(250, 140))
        self.rear_camera.setMaximumSize(QSize(250, 140))
        self.rear_camera.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.rear_camera, 3, 4, 1, 1)

        self.label = QLabel(self.layoutWidget1)
        self.label.setObjectName(u"label")
        self.label.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.label, 4, 0, 1, 1)

        self.label_2 = QLabel(self.layoutWidget1)
        self.label_2.setObjectName(u"label_2")
        self.label_2.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.label_2, 4, 1, 1, 1)

        self.label_3 = QLabel(self.layoutWidget1)
        self.label_3.setObjectName(u"label_3")
        self.label_3.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.label_3, 4, 2, 1, 1)

        self.label_7 = QLabel(self.layoutWidget1)
        self.label_7.setObjectName(u"label_7")
        self.label_7.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.label_7, 4, 3, 1, 1)

        self.label_5 = QLabel(self.layoutWidget1)
        self.label_5.setObjectName(u"label_5")
        sizePolicy2 = QSizePolicy(QSizePolicy.Preferred, QSizePolicy.Preferred)
        sizePolicy2.setHorizontalStretch(0)
        sizePolicy2.setVerticalStretch(0)
        sizePolicy2.setHeightForWidth(self.label_5.sizePolicy().hasHeightForWidth())
        self.label_5.setSizePolicy(sizePolicy2)
        self.label_5.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.label_5, 4, 4, 1, 1)

        self.left_rear_camera = QLabel(self.layoutWidget1)
        self.left_rear_camera.setObjectName(u"left_rear_camera")
        self.left_rear_camera.setMinimumSize(QSize(250, 140))
        self.left_rear_camera.setMaximumSize(QSize(250, 140))
        self.left_rear_camera.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.left_rear_camera, 5, 0, 1, 1)

        self.left_front_camera = QLabel(self.layoutWidget1)
        self.left_front_camera.setObjectName(u"left_front_camera")
        self.left_front_camera.setMinimumSize(QSize(250, 140))
        self.left_front_camera.setMaximumSize(QSize(250, 140))
        self.left_front_camera.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.left_front_camera, 5, 1, 1, 1)

        self.center_camera_fov120 = QLabel(self.layoutWidget1)
        self.center_camera_fov120.setObjectName(u"center_camera_fov120")
        self.center_camera_fov120.setMinimumSize(QSize(250, 140))
        self.center_camera_fov120.setMaximumSize(QSize(250, 140))
        self.center_camera_fov120.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.center_camera_fov120, 5, 2, 1, 1)

        self.right_front_camera = QLabel(self.layoutWidget1)
        self.right_front_camera.setObjectName(u"right_front_camera")
        self.right_front_camera.setMinimumSize(QSize(250, 140))
        self.right_front_camera.setMaximumSize(QSize(250, 140))
        self.right_front_camera.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.right_front_camera, 5, 3, 1, 1)

        self.right_rear_camera = QLabel(self.layoutWidget1)
        self.right_rear_camera.setObjectName(u"right_rear_camera")
        self.right_rear_camera.setMinimumSize(QSize(250, 140))
        self.right_rear_camera.setMaximumSize(QSize(250, 140))
        self.right_rear_camera.setAlignment(Qt.AlignCenter)

        self.gridLayout.addWidget(self.right_rear_camera, 5, 4, 1, 1)

        MainWindow.setCentralWidget(self.centralwidget)
        self.BtnPlay.raise_()
        self.LabelCurrentCase.raise_()
        self.layoutWidget.raise_()
        self.layoutWidget.raise_()
        self.TextBrowserConsoleOutput.raise_()
        self.BtnSelectCase.raise_()
        self.TextBrowserCurrentCase.raise_()
        self.LabelConsoleOutput.raise_()
        self.menubar = QMenuBar(MainWindow)
        self.menubar.setObjectName(u"menubar")
        self.menubar.setGeometry(QRect(0, 0, 1280, 25))
        MainWindow.setMenuBar(self.menubar)
        self.statusbar = QStatusBar(MainWindow)
        self.statusbar.setObjectName(u"statusbar")
        MainWindow.setStatusBar(self.statusbar)

        self.retranslateUi(MainWindow)

        QMetaObject.connectSlotsByName(MainWindow)
    # setupUi

    def retranslateUi(self, MainWindow):
        MainWindow.setWindowTitle(QCoreApplication.translate("MainWindow", u"MainWindow", None))
        self.LabelConsoleOutput.setText(QCoreApplication.translate("MainWindow", u"Console Output", None))
        self.BtnSelectCase.setText(QCoreApplication.translate("MainWindow", u"Select", None))
        self.BtnPlay.setText(QCoreApplication.translate("MainWindow", u"Play", None))
        self.LabelCurrentCase.setText(QCoreApplication.translate("MainWindow", u"Current Case:", None))
        self.label_8.setText(QCoreApplication.translate("MainWindow", u"Speed (km/h)", None))
        self.label_10.setText(QCoreApplication.translate("MainWindow", u"Yawrate \uff08rad/s\uff09", None))
        self.label_4.setText(QCoreApplication.translate("MainWindow", u"center_camera_fov30", None))
        self.center_camera_fov30.setText("")
        self.label_6.setText(QCoreApplication.translate("MainWindow", u"rear_camera", None))
        self.rear_camera.setText("")
        self.label.setText(QCoreApplication.translate("MainWindow", u"left_rear_camera", None))
        self.label_2.setText(QCoreApplication.translate("MainWindow", u"left_front_camera", None))
        self.label_3.setText(QCoreApplication.translate("MainWindow", u"center_camera_fov120", None))
        self.label_7.setText(QCoreApplication.translate("MainWindow", u"right_front_camera", None))
        self.label_5.setText(QCoreApplication.translate("MainWindow", u"right_rear_camera", None))
        self.left_rear_camera.setText("")
        self.left_front_camera.setText("")
        self.center_camera_fov120.setText("")
        self.right_front_camera.setText("")
        self.right_rear_camera.setText("")
    # retranslateUi

