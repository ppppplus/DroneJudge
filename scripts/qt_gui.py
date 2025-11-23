'''
Author: Mrasamu
Date: 2024-12-08 01:15:00
LastEditors: Mrasamu
LastEditTime: 2024-12-14 11:33:13
description: file content
FilePath: /cursor/qt_gui.py
'''
# -*- coding: utf-8 -*-

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt

# from ros_video_display import ROSVideoDisplay

class Ui_MainWindow(object):
    def setupUi(self, MainWindow):
        # 设置窗口基本属性
        MainWindow.setObjectName("MainWindow")
        MainWindow.resize(1920, 1080)  # 设置初始窗口大小为1920x1080
        MainWindow.setMinimumSize(1000, 800)  # 保持最小尺寸限制
        
        # 设置窗口样式
        MainWindow.setStyleSheet("""
            QMainWindow {
                background-color: #f5f6fa;
            }
            QWidget {
                font-family: 'Microsoft YaHei UI', 'Segoe UI', 'PingFang SC', sans-serif;
            }
            QPushButton {
                font-size: 24px;
                padding: 10px;
                border-radius: 5px;
                border: 1px solid #dcdde1;
                background-color: #f5f6fa;
            }
            QPushButton:hover {
                background-color: #dcdde1;
            }
            QPushButton:pressed {
                background-color: #718093;
                color: white;
            }
            QPushButton:disabled {
                background-color: #718093;
                color: white;
            }
        """)
        
        self.centralwidget = QtWidgets.QWidget(MainWindow)
        self.centralwidget.setObjectName("centralwidget")
        
        # 创建主布局
        self.mainLayout = QtWidgets.QVBoxLayout(self.centralwidget)
        self.mainLayout.setSpacing(10)
        self.mainLayout.setContentsMargins(20, 20, 20, 20)
        # 创建顶部信息卡片
        self.infoCard = QtWidgets.QWidget()
        self.infoCard.setStyleSheet("""
            QWidget {
                background-color: white;
                border-radius: 15px;
                border: 1px solid #e0e0e0;
            }
        """)

        # 使用 GridLayout，左边按钮跨两行，右边三列竖排
        self.infoLayout = QtWidgets.QGridLayout(self.infoCard)
        self.infoLayout.setContentsMargins(30, 20, 30, 20)
        self.infoLayout.setHorizontalSpacing(30)
        self.infoLayout.setVerticalSpacing(8)

        # ===== 左侧：按钮列（跨两行） =====
        self.buttonLayout = QtWidgets.QVBoxLayout()
        self.buttonLayout.setContentsMargins(0, 0, 0, 0)
        self.buttonLayout.setSpacing(10)

        # “开始计时”按钮
        self.timerStartButton = QtWidgets.QPushButton("开始计时")
        self.timerStartButton.setFixedWidth(150)
        self.timerStartButton.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.buttonLayout.addWidget(self.timerStartButton, stretch=1)

        # “停止计时”按钮
        self.timerStopButton = QtWidgets.QPushButton("停止计时")
        self.timerStopButton.setFixedWidth(150)
        self.timerStopButton.setEnabled(False)
        self.timerStopButton.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.buttonLayout.addWidget(self.timerStopButton, stretch=1)

        # “重置”按钮
        self.refreshButton = QtWidgets.QPushButton("重置")
        self.refreshButton.setFixedWidth(150)
        self.refreshButton.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.buttonLayout.addWidget(self.refreshButton, stretch=1)

        # 把整个列放入 GridLayout，占两行，高度随右侧变化
        self.infoLayout.addLayout(self.buttonLayout, 0, 0, 2, 1)

        # ===== 中间一：队伍名称 =====
        self.teamLayout = QtWidgets.QVBoxLayout()
        self.teamLayout.setSpacing(5)
        self.teamLayout.setContentsMargins(0, 0, 0, 0)

        # 上半部分：标签
        self.teamLabel = QtWidgets.QLabel("队伍名称")
        self.teamLabel.setAlignment(Qt.AlignCenter)
        self.teamLabel.setStyleSheet("color:#7f8c8d; font-size:36px;")
        # 允许随父布局垂直拉伸
        self.teamLabel.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.teamLayout.addWidget(self.teamLabel, stretch=1)

        # 下半部分：下拉框
        self.teamComboBox = QtWidgets.QComboBox()
        self.teamComboBox.setStyleSheet("font-size:36px; font-weight:bold; color:#2c3e50;")
        # 移除固定高度，允许伸缩
        self.teamComboBox.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.teamLayout.addWidget(self.teamComboBox, stretch=1)

        # ===== 中间二：用时 =====
        self.timeLayout = QtWidgets.QVBoxLayout()
        self.timeLayout.setSpacing(5)
        self.timeLayout.setContentsMargins(0, 0, 0, 0)

        self.timerLabel = QtWidgets.QLabel("用时")
        self.timerLabel.setAlignment(Qt.AlignCenter)
        self.timerLabel.setStyleSheet("color:#7f8c8d; font-size:36px;")
        self.timerLabel.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.timeLayout.addWidget(self.timerLabel, stretch=1)

        self.timerDisplay = QtWidgets.QLabel("00:00.000")
        self.timerDisplay.setAlignment(Qt.AlignCenter)
        self.timerDisplay.setStyleSheet("font-size:48px; font-weight:bold; color:#2c3e50;")
        self.timerDisplay.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.timeLayout.addWidget(self.timerDisplay, stretch=1)

        # ===== 右侧：得分 =====
        self.scoreLayout = QtWidgets.QVBoxLayout()
        self.scoreLayout.setSpacing(5)
        self.scoreLayout.setContentsMargins(0, 0, 0, 0)

        self.scoreLabel = QtWidgets.QLabel("当前得分")
        self.scoreLabel.setAlignment(Qt.AlignCenter)
        self.scoreLabel.setStyleSheet("color:#7f8c8d; font-size:36px;")
        self.scoreLabel.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.scoreLayout.addWidget(self.scoreLabel, stretch=1)

        self.scoreDisplay = QtWidgets.QLabel("0")
        self.scoreDisplay.setAlignment(Qt.AlignCenter)
        self.scoreDisplay.setStyleSheet("font-size:72px; font-weight:bold; color:#e74c3c;")
        self.scoreDisplay.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.scoreLayout.addWidget(self.scoreDisplay, stretch=1)

        # ===== 把三列放到 GridLayout =====
        self.infoLayout.addLayout(self.teamLayout, 0, 1, 2, 1)
        self.infoLayout.addLayout(self.timeLayout, 0, 2, 2, 1)
        self.infoLayout.addLayout(self.scoreLayout, 0, 3, 2, 1)

        # ===== 保证行列对齐 =====
        self.infoLayout.setColumnStretch(1, 1)
        self.infoLayout.setColumnStretch(2, 1)
        self.infoLayout.setColumnStretch(3, 1)
        self.infoLayout.setRowStretch(0, 1)
        self.infoLayout.setRowStretch(1, 2)

        # 将信息卡片添加到主布局
        self.mainLayout.addWidget(self.infoCard)
        
        # 创建内容区域
        self.contentArea = QtWidgets.QHBoxLayout()
        self.contentArea.setSpacing(20)
        
        # 左侧结果显示区域
        self.resultsCard = QtWidgets.QWidget()
        self.resultsCard.setStyleSheet("""
            QWidget {
                background-color: white;
                border-radius: 15px;
                border: 1px solid #e0e0e0;
            }
            QLabel {
                color: #2c3e50;
                font-size: 36px;
                font-weight: bold;
                padding: 5px;
                border: 1px solid #e0e0e0;
                background-color: #f8f9fa;
                border-radius: 5px;
            }
            QPushButton {
                font-size: 18px;
                padding: 10px;
                background-color: none;     /* 初始无底色 */
                color: #2c3e50;
                border-radius: 5px;
                border: 1px solid #cccccc;
            }
            QPushButton:hover {
                background-color: #45a049;
            }
        """)

        self.resultsLayout = QtWidgets.QVBoxLayout(self.resultsCard)
        self.resultsLayout.setContentsMargins(20, 20, 20, 20)

        # 创建一个顶部按钮布局，包含"起飞"和"降落"按钮
        topLayout = QtWidgets.QVBoxLayout()
        self.takeoffButton = QtWidgets.QPushButton("起飞成功")
        self.landingButton = QtWidgets.QPushButton("降落成功")
        topLayout.addWidget(self.takeoffButton)
        topLayout.addWidget(self.landingButton)

        circleLayout = QtWidgets.QGridLayout()
        circleLayout.setSpacing(15)

        # --- 第一行：正确答案 ---
        titleCorrect = QtWidgets.QLabel("正确答案：")
        titleCorrect.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        titleCorrect.setStyleSheet("font-size: 28px; font-weight: bold;")
        circleLayout.addWidget(titleCorrect, 0, 0)

        self.correct_labels = []
        for i in range(2):
            btn = QtWidgets.QPushButton("")
            btn.setFixedSize(36, 36)
            btn.setEnabled(False)
            btn.setStyleSheet("""
                background-color: #00aaff;
                border-radius: 18px;
                border: 2px solid #0077cc;
            """)
            self.correct_labels.append(btn)
            circleLayout.addWidget(btn, 0, i + 1)

        # --- 第二行：识别结果 ---
        titleResult = QtWidgets.QLabel("识别结果：")
        titleResult.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        titleResult.setStyleSheet("font-size: 28px; font-weight: bold;")
        circleLayout.addWidget(titleResult, 1, 0)

        self.result_labels = []
        for i in range(2):
            btn = QtWidgets.QPushButton("")
            btn.setFixedSize(36, 36)
            btn.setEnabled(False)
            btn.setStyleSheet("""
                background-color: #ffaa00;
                border-radius: 18px;
                border: 2px solid #cc7700;
            """)
            self.result_labels.append(btn)
            circleLayout.addWidget(btn, 1, i + 1)
        # --- 红点穿窗 ---
        windowsGroup = QtWidgets.QWidget()
        windowsGroup.setStyleSheet("""
            QWidget {
                background-color: #f8f9fa;
                border: 2px solid #cccccc;
                border-radius: 10px;
            }
        """)

        windowsGroupLayout = QtWidgets.QHBoxLayout(windowsGroup)
        windowsGroupLayout.setContentsMargins(15, 15, 15, 15)
        windowsGroupLayout.setSpacing(20)
        self.window_buttons = []

        for i in range(3):
            window = QtWidgets.QPushButton("")
            window.setFixedSize(80, 40)
            window.setEnabled(True)
            window.setCheckable(True)  # 使按钮可 toggle
            
            window.setStyleSheet("""
                QPushButton {
                    background-color: #87CEEB;  /* 天蓝色 */
                    border: 2px solid #3498db;
                    border-radius: 5px;
                }
                QPushButton:checked {
                    background-color: #ff5555;
                    border: 2px solid #cc0000;
                }
            """)

            # 点击信号
            # window.clicked.connect(lambda _, idx=i: self.on_window_clicked(idx))

            self.window_buttons.append(window)
            windowsGroupLayout.addWidget(window)

        # --- 九宫格白板容器 ---
        self.boardWidget = QtWidgets.QWidget()
        self.boardWidget.setStyleSheet("""
            QWidget {
                background-color: #ffffff;
                border-radius: 15px;
                border: 1px solid #e0e0e0;
            }
        """)
        boardLayout = QtWidgets.QVBoxLayout(self.boardWidget)
        boardLayout.setContentsMargins(20, 20, 20, 20)

        # --- 九宫格布局 ---
        gridLayout = QtWidgets.QGridLayout()
        gridLayout.setSpacing(20)      # 每个圆之间的间隔
        gridLayout.setContentsMargins(10, 10, 10, 10)

        self.grid_buttons = []         # 存 9 个圆按钮

        for i in range(3):
            row = []
            for j in range(3):
                btn = QtWidgets.QPushButton("")
                btn.setFixedSize(120, 120)         # 圆直径
                btn.setEnabled(False)              # 默认不可点（你可以改成 True）
                btn.setStyleSheet("""
                    QPushButton {
                        background-color: #cccccc;
                        border-radius: 60px;       /* 保证是圆 */
                        border: 2px solid #999999;
                    }
                """)

                gridLayout.addWidget(btn, i, j)
                row.append(btn)

            self.grid_buttons.append(row)

        boardLayout.addLayout(gridLayout)

        # 你原来 resultsLayout = QVBoxLayout(self.resultsCard) 已经有内容了
        # 只需要把整个“九宫格白板”加进去
        
        topRowLayout = QtWidgets.QHBoxLayout()
        # 左侧按钮是一个垂直布局
        topRowLayout.addLayout(topLayout)
        # 右侧是正确答案 + 识别结果（2x3）
        topRowLayout.addLayout(circleLayout)
        # 把这一行（按钮+圆圈）加入总布局
        self.resultsLayout.addLayout(topRowLayout)
        # 加入窗户
        self.resultsLayout.addWidget(windowsGroup)
        # 再加入九宫格
        # self.resultsLayout.addLayout(gridLayout)
        self.resultsLayout.addWidget(self.boardWidget)
        # 让所有内容靠上
        self.resultsLayout.addStretch(1)


        # 右侧视频区域
        self.videoCard = QtWidgets.QWidget()
        self.videoCard.setStyleSheet("""
            QWidget {
                background-color: white;
                border-radius: 15px;
                border: 1px solid #e0e0e0;
            }
            QLabel {
                color: #2c3e50;
                font-size: 36px;
                font-weight: bold;
                padding: 10px 0;
            }
        """)
        
        self.videoLayout = QtWidgets.QVBoxLayout(self.videoCard)
        self.videoLayout.setContentsMargins(20, 20, 20, 20)
        
        self.videoLabel = QtWidgets.QLabel("实时视频流")
        self.videoLayout.addWidget(self.videoLabel)
        
        # 替换 self.videoDisplay = ROSVideoDisplay()
        self.videoDisplay = QtWidgets.QLabel()
        self.videoDisplay.setMinimumSize(800, 600)
        self.videoDisplay.setStyleSheet("""
            QLabel {
                border: 2px solid #e0e0e0;
                border-radius: 10px;
                padding: 0px;
                background-color: #000000;
            }
        """)
        self.videoDisplay.setAlignment(QtCore.Qt.AlignCenter)
        self.videoDisplay.setText("等待视频流...")
        self.videoLayout.addWidget(self.videoDisplay)
        
        # 将左右两部分添加到内容区域
        self.contentArea.addWidget(self.resultsCard, 1)
        self.contentArea.addWidget(self.videoCard, 2)
        
        # 将内容区域添加到主布局
        self.mainLayout.addLayout(self.contentArea)
        
        MainWindow.setCentralWidget(self.centralwidget)
        
        # 创建状态栏
        self.statusbar = QtWidgets.QStatusBar(MainWindow)
        self.statusbar.setStyleSheet("""
            QStatusBar {
                background-color: white;
                color: #7f8c8d;
            }
        """)
        MainWindow.setStatusBar(self.statusbar)

        self.retranslateUi(MainWindow)
        QtCore.QMetaObject.connectSlotsByName(MainWindow)

    def retranslateUi(self, MainWindow):
        _translate = QtCore.QCoreApplication.translate
        MainWindow.setWindowTitle(_translate("MainWindow", "无人机比赛裁判系统"))