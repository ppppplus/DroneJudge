#!/usr/bin/env python
# -*- coding: utf-8 -*-

import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

import sys, os
import multiprocessing
from PyQt5.QtWidgets import QApplication, QMainWindow, QPushButton, QWidget, QHBoxLayout, QVBoxLayout, QLabel, QGridLayout
from PyQt5.QtCore import QTimer, QTime, Qt
from std_msgs.msg import String
from qt_gui import Ui_MainWindow
import yaml
from sensor_msgs.msg import Image, CompressedImage
import cv2
from cv_bridge import CvBridge
from PyQt5.QtGui import QImage, QPixmap
import argparse
import rospy
import numpy as np
import random

# =================== ROS Worker 子进程 =================== #
def ros_worker(master_uri, local_ip, rmtt_name, queue):
    """子进程：连接指定 ROS_MASTER_URI，转发消息到队列"""
    os.environ["ROS_MASTER_URI"] = master_uri
    os.environ["ROS_IP"] = local_ip
    rospy.init_node("qt_visualizer_worker", anonymous=True, disable_signals=True)
    print(f"[INFO] ROS_MASTER_URI={master_uri}, ROS_IP={local_ip}, rmtt_name={rmtt_name}")
    def judge_cb(msg):
        queue.put(("judge", msg.data))

    bridge = CvBridge()

    def image_cb(data):
        try:
            np_arr = np.fromstring(data.data, np.uint8)
            cv_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
            queue.put(("image", cv_image))
        except Exception as e:
            rospy.logerr(f"图像转换失败: {e}")

    rospy.Subscriber("/judge", String, judge_cb)
    rospy.Subscriber(f"/{rmtt_name}/image_raw/compressed", CompressedImage, image_cb)

    rospy.spin()


# =================== 主窗口 GUI =================== #
class RosVisualizer(QMainWindow):
    def __init__(self, local_ip):
        super(RosVisualizer, self).__init__()
        self.local_ip = local_ip
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)

        # 队伍列表
        teams = self.load_team_list()
        for t in teams:
            self.ui.teamComboBox.addItem(t["name"], t.get("ros_master", ""))
        self.ui.teamComboBox.currentTextChanged.connect(self.update_team_name)

        # 按钮绑定
        self.ui.timerStartButton.clicked.connect(self.start_match_timer)
        self.ui.timerStopButton.clicked.connect(self.stop_match_timer)
        self.ui.takeoffButton.clicked.connect(self.handle_takeoff)
        self.ui.landingButton.clicked.connect(self.handle_landing)
        self.ui.refreshButton.clicked.connect(self.reset_all)

        # 状态变量
        self.takeoff_done = False
        self.landing_done = False
        self.recog_done = False
        self.match_timer = QTime(0, 0)
        self.match_timer_running = False

        # 分数系统变量
        self.score = 0
        # 记录九宫格中被标红的编号（字符串 "1".."9"）
        self.btn_red_numbers = set()
        # 记录已点击并计分的红圈编号（字符串）
        self.btn_clicked_reds = set()
        # 记录 judge 颜色判定最近一次被处理的字符串，避免重复多次计分
        # self.last_judge_payload = None

        # 初始化穿窗
        self.clicked_target = None
        self.setup_window_buttons()

        # 初始化九宫格事件
        self.init_btn_click_events()

        # 不再显示固定编号文字
        self.fixed_positions = {}

        # 设置识别判定区（一行：起飞 按钮 + 正确色2 + 识别色2 + 降落按钮）
        self.setup_judge_area()

        # 定时器：统一刷新 GUI 和 ROS 消息
        self.gui_timer = QTimer()
        self.gui_timer.timeout.connect(self.update_gui)
        self.gui_timer.start(100)

        # ROS Worker 子进程
        self.ros_proc = None
        self.ros_queue = None

        # 初次重置：生成九宫格红点与正确答案
        self.reset_all()

    # ---------------- 队伍管理 ---------------- #
    def load_team_list(self):
        team_file = os.path.join(os.path.dirname(__file__), "teams.yaml")
        try:
            with open(team_file, "r", encoding="utf-8") as f:
                config = yaml.safe_load(f)
            return config.get("teams", [])
        except Exception as e:
            print(f"[Error] 加载队伍列表失败: {e}")
            return []

    def update_team_name(self, name):
        index = self.ui.teamComboBox.currentIndex()
        new_master = self.ui.teamComboBox.itemData(index)
        rmtt_name = self.ui.teamComboBox.itemData(index, role=Qt.UserRole+1)

        # 停掉旧的 worker
        if self.ros_proc:
            self.ros_proc.terminate()
            self.ros_proc = None
        print(f"start new worker of {name}")
        # 启动新的 worker
        q = multiprocessing.Queue()
        p = multiprocessing.Process(target=ros_worker, args=(new_master, self.local_ip, rmtt_name, q))
        p.start()
        self.ros_proc = p
        self.ros_queue = q

        # 切换队伍时重置（按你的要求：每次切换队伍会重新标注九宫格与正确答案）
        self.reset_all()

    # ---------------- ROS 消息处理 ---------------- #
    def handle_ros_msg(self, topic, data):
        """处理 /judge 消息：集成分数逻辑"""
        if topic != "judge":
            return

        msg = data.strip()

        # ---- 颜色判定（例如 "rg","rb"） ----
        if not self.recog_done:
            if len(msg) == 2 and all(c in 'rgb' for c in msg.lower()):
                # 避免对相同 payload 重复计分：只处理不同于上一次的 payload
                # if msg != self.last_judge_payload:
                    # self.last_judge_payload = msg
                self.handle_color_judge_payload(msg.lower())
                return

    def handle_color_judge_payload(self, payload):
        """
        payload 示例: "rg","rb" 等（两个字符，每个是 r/g/b）
        把 payload 填入下排两个圆，并按与上排正确答案匹配数计分（每正确一个 +10）
        匹配要求顺序对：颜色和位置都必须一致才算正确。
        """
        p = payload.lower()
        print(p)
        if len(p) != 2:
            return

        # 映射颜色
        color_map = {'r': '#FF0000', 'g': '#27ae60', 'b': '#3498db'}

        correct_chars = [lbl.property("color_char") for lbl in self.correct_labels]
        print("correct_chars:", correct_chars)

        # 更新下排显示（识别结果）并计分
        add_score = 0
        for i, ch in enumerate(p):
            btn = self.result_labels[i]
            # 根据颜色字符设置显示颜色
            btn.setStyleSheet(f"background-color: {color_map.get(ch, '#ffffff')}; border-radius: 18px; border: 1px solid #999;")
            btn.setProperty("color_char", ch)
            # print(f"设置按钮 {i+1} 颜色为: {color_map.get(ch, '#ffffff')}，字符: {ch}")
            
            # 判断颜色和位置是否匹配
            if str(ch) == correct_chars[i]:
                add_score += 10

        # 增加分数
        self.score += add_score
        self.recog_done = True
        # 更新得分显示
        self.ui.scoreDisplay.setText(str(self.score))

        # print(f"本次得分: {add_score}, 总得分: {self.score}")


    # ---------------- GUI 更新 ---------------- #
    def update_gui(self):
        # 从队列读取 ROS worker 消息
        if self.ros_queue and not self.ros_queue.empty():
            topic, data = self.ros_queue.get()
            if topic == "image":
                self.update_video_display(data)
            else:
                self.handle_ros_msg(topic, data)

        # 更新计时器
        if self.match_timer_running:
            self.match_timer = self.match_timer.addMSecs(100)
            self.ui.timerDisplay.setText(self.match_timer.toString("mm:ss.zzz"))

        # 更新分数显示（周期性同步）
        self.ui.scoreDisplay.setText(str(self.score))

    def update_video_display(self, frame):
        """frame 是 numpy 数组 (H, W, 3)"""
        h, w, ch = frame.shape
        bytes_per_line = 3 * w
        q_img = QImage(frame.data, w, h, bytes_per_line, QImage.Format_RGB888)
        self.ui.videoDisplay.setPixmap(QPixmap.fromImage(q_img))

    def closeEvent(self, event):
        if self.ros_proc:
            self.ros_proc.terminate()
        event.accept()

    # ---------------- 比赛控制 ---------------- #
    def start_match_timer(self):
        self.match_timer_running = True
        self.match_timer = QTime(0, 0)
        self.ui.timerStartButton.setEnabled(False)
        self.ui.timerStopButton.setEnabled(True)

    def stop_match_timer(self):
        self.match_timer_running = False
        self.ui.timerStartButton.setEnabled(True)
        self.ui.timerStopButton.setEnabled(False)

    # ---------------- 起飞和降落按钮 ---------------- #
    def handle_takeoff(self):
        if not self.takeoff_done:
            self.takeoff_done = True
            self.ui.takeoffButton.setEnabled(False)
            self.ui.takeoffButton.setStyleSheet("background-color: #27ae60; color: white;")
            self.score += 15
            self.ui.scoreDisplay.setText(str(self.score))

    def handle_landing(self):
        if not self.landing_done:
            self.landing_done = True
            self.ui.landingButton.setEnabled(False)
            self.ui.landingButton.setStyleSheet("background-color: #27ae60; color: white;")
            self.score += 15
            self.ui.scoreDisplay.setText(str(self.score))

    # ---------------- 穿窗按钮 ---------------- #
    def setup_window_buttons(self):
        """
        负责绑定按钮点击事件，并随机选一个窗户作为目标窗户
        """
        # 随机选择一个窗户作为目标窗户
        self.target_window = random.randint(0, len(self.ui.window_buttons) - 1)
        
        # 将目标窗户标红
        self.ui.window_buttons[self.target_window].setStyleSheet("""
            QPushButton {
                background-color: red;
                border: 2px solid #cc0000;
                border-radius: 5px;
            }
        """)

        # 绑定点击事件
        for idx, window in enumerate(self.ui.window_buttons):
            window.clicked.connect(lambda _, idx=idx: self.on_window_clicked(idx))

    def on_window_clicked(self, index):
        """
        处理窗户按钮点击事件。
        如果点击的是目标窗户，更新分数并改变窗户颜色
        """
        # print(f"窗口 {index + 1} 被点击")
        
        if index == self.target_window:
            if not self.clicked_target:
                # 如果目标窗户未被点击过，加10分，标为绿色
                self.score += 20
                self.ui.window_buttons[index].setStyleSheet("""
                    QPushButton {
                        background-color: green;
                        border: 2px solid #00cc00;
                        border-radius: 5px;
                    }
                """)
                self.clicked_target = True  # 标记目标窗户已点击
            else:
                # 如果目标窗户已经被点击过，扣回分数，重新标红
                self.score -= 20
                self.ui.window_buttons[index].setStyleSheet("""
                    QPushButton {
                        background-color: red;
                        border: 2px solid #cc0000;
                        border-radius: 5px;
                    }
                """)
                self.clicked_target = False  # 目标窗户未点击状态
                
            # 更新分数显示
            self.ui.scoreDisplay.setText(str(self.score))

    # ---------------- 九宫格点击事件 ---------------- #
    # --- 设置按钮颜色和文字 ---
    def set_btn_color_and_text(self, btn, color, text=""):
        """
        设置按钮背景色和按钮上显示的文字
        """
        btn.setStyleSheet(f"""
            QPushButton {{
                background-color: {color};
                border-radius: 60px;
                border: 2px solid #999999;
                font-size: 24px;
                font-weight: bold;
                color: white;
            }}
        """)
        btn.setText(text)

    # --- 初始化九宫格按钮 ---
    def init_btn_click_events(self):
        """绑定每个九宫格按钮的点击事件，并初始化状态"""
        self.num_to_pos = {
            "1": (0, 0), "2": (0, 1), "3": (0, 2),
            "4": (1, 0), "5": (1, 1), "6": (1, 2),
            "7": (2, 0), "8": (2, 1), "9": (2, 2)
        }

        # self.btn_red_numbers = set()
        # self.btn_clicked_reds = set()   # 当前已点击变绿的红色按钮集合

        for num, pos in self.num_to_pos.items():
            btn = self.ui.grid_buttons[pos[0]][pos[1]]
            btn.clicked.connect(lambda _, n=num: self.handle_btn_click(n))
            self.set_btn_color_and_text(btn, "#cccccc", "")
            btn.setEnabled(True)
            btn.setProperty("grid_num", num)
            btn.setProperty("active", False)

    # --- 点击按钮处理函数（可逆计分） ---
    def handle_btn_click(self, number):
        pos = self.num_to_pos.get(number)
        if not pos:
            return

        btn = self.ui.grid_buttons[pos[0]][pos[1]]

        if number not in self.btn_red_numbers:
            return  # 非红按钮不处理

        # 可逆逻辑
        if number in self.btn_clicked_reds:
            # 已变绿，再点击 → 变红，扣分
            self.set_btn_color_and_text(btn, "#e74c3c", btn.text())  # 保留顺序数字
            self.btn_clicked_reds.remove(number)
            self.score -= 10
        else:
            # 未点击 → 变绿，加分
            self.set_btn_color_and_text(btn, "#27ae60", btn.text())
            self.btn_clicked_reds.add(number)
            self.score += 10

        self.ui.scoreDisplay.setText(str(self.score))

    # --- 标记红色按钮函数（带顺序数字） ---
    def mark_red_buttons(self, red_numbers):
        """
        red_numbers: list，表示本轮红色按钮顺序，例如 ["3", "7", "1"]
        """
        self.btn_red_numbers = set(red_numbers)
        self.btn_clicked_reds.clear()

        for idx, num in enumerate(red_numbers, start=1):
            pos = self.num_to_pos[num]
            btn = self.ui.grid_buttons[pos[0]][pos[1]]
            self.set_btn_color_and_text(btn, "#e74c3c", str(idx))  # 红色 + 顺序数字
            btn.setEnabled(True)

        # 其他按钮恢复灰色、不可点击
        for num, pos in self.num_to_pos.items():
            if num not in self.btn_red_numbers:
                btn = self.ui.grid_buttons[pos[0]][pos[1]]
                self.set_btn_color_and_text(btn, "#cccccc", "")
                btn.setEnabled(False)

    # ---------------- 识别判定区 UI 初始化（改为一行） ---------------- #
    def set_button_green(self, btn):
        btn.setStyleSheet(
            "font-size: 18px; padding: 10px; border-radius: 5px; "
            "background-color: #4CAF50; color: white;"
        )

    def setup_judge_area(self):
        self.correct_labels = self.ui.correct_labels
        self.result_labels = self.ui.result_labels

        # --- 按钮引用 ---
        self.takeoffButton = self.ui.takeoffButton
        self.landingButton = self.ui.landingButton

        # --- 点击按钮变绿 ---
        self.takeoffButton.clicked.connect(
            lambda: self.set_button_green(self.takeoffButton)
        )
        self.landingButton.clicked.connect(
            lambda: self.set_button_green(self.landingButton)
        )

    # ---------------- 重置 ---------------- #
    def reset_windows(self):
        for idx, window in enumerate(self.ui.window_buttons):
            window.setStyleSheet("""
                    QPushButton {
                        background-color: #87CEEB;
                        border: 2px solid #cc0000;
                        border-radius: 5px;
                    }
                """)
        # 随机选择一个窗户作为目标窗户
        self.target_window = random.randint(0, len(self.ui.window_buttons) - 1)
        
        # 将目标窗户标红
        self.ui.window_buttons[self.target_window].setStyleSheet("""
            QPushButton {
                background-color: red;
                border: 2px solid #cc0000;
                border-radius: 5px;
            }
        """)

    def reset_lights(self):
        # 网格：样式/状态清空（不显示任何文字），并随机选择 3 个编号设为红色（不显示编号）
        # for num, pos in self.num_to_pos.items():
        #     try:
        #         btn = self.ui.grid_buttons[pos[0]][pos[1]]
        #         btn.setStyleSheet("""
        #             QPushButton {
        #                 background-color: #cccccc;
        #                 border-radius: 60px;
        #                 border: 2px solid #999999;
        #             }
        #         """)

        #         # 存储属性（可选：扩展用）
        #         btn.setProperty("grid_num", num)
        #         btn.setProperty("active", False)
        #     except Exception:
        #         continue

        # 随机选 3 个不同编号设为红色（不显示数字）
        try:
            choose = random.sample(list(self.num_to_pos.keys()), 3)
        except Exception:
            choose = []
        # self.btn_red_numbers = set(choose)
        self.mark_red_buttons(choose)
        # for num in choose:
        #     pos = self.num_to_pos[num]
        #     try:
        #         btn = self.ui.grid_buttons[pos[0]][pos[1]]
        #         btn.setStyleSheet("""
        #             QPushButton {
        #                 background-color: #FF0000;
        #                 border-radius: 60px;
        #                 border: 2px solid #999999;
        #             }
        #         """)

        #     except Exception:
        #         continue

    def reset_all(self):
        # 分数与识别记录
        self.score = 0
        self.ui.scoreDisplay.setText("0")
        self.btn_red_numbers.clear()
        self.btn_clicked_reds.clear()
        self.clicked_target = None
        # self.last_judge_payload = None
        if hasattr(self, "legacy_recognition_results"):
            self.legacy_recognition_results.clear()

        # 计时器
        self.match_timer = QTime(0, 0)
        self.match_timer_running = False
        self.ui.timerDisplay.setText("00:00.000")
        self.ui.timerStartButton.setEnabled(True)
        self.ui.timerStopButton.setEnabled(False)

        # 起飞/降落按钮恢复（位置已在 judge_area）
        self.takeoff_done = False
        self.landing_done = False
        self.recog_done = False
        self.ui.takeoffButton.setEnabled(True)
        self.ui.takeoffButton.setStyleSheet("")
        self.ui.landingButton.setEnabled(True)
        self.ui.landingButton.setStyleSheet("")

        # 窗户
        self.reset_windows()

        # 九宫格感应灯
        self.reset_lights()

        # 识别判定区：生成新的正确答案并清除识别结果显示
        self.generate_correct_answer()
        for btn in self.result_labels:
            btn.setStyleSheet("background-color: #ffffff; border-radius: 18px; border: 1px solid #999;")
            btn.setProperty("color_char", None)

    def generate_correct_answer(self):
        """
        从 RGB 三色中选择两种作为正确答案（不重复），并填入上排两个圆（self.correct_labels）。
        使用字符 'r','g','b' 存储在属性 color_char 中。
        """
        choices = random.sample(['r', 'g', 'b'], 2)
        color_map = {'r': '#FF0000', 'g': '#27ae60', 'b': '#3498db'}
        for i, ch in enumerate(choices):
            btn = self.correct_labels[i]
            btn.setStyleSheet(f"background-color: {color_map.get(ch, '#ffffff')}; border-radius: 18px; border: 1px solid #999;")
            btn.setProperty("color_char", ch)

    # ---------------- 主入口 ---------------- #

def main(local_ip):
    multiprocessing.set_start_method("spawn")
    app = QApplication(sys.argv)
    window = RosVisualizer(local_ip)
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='judge')
    parser.add_argument('--local_ip', type=str, help='local ip')
    args = parser.parse_args()
    main(args.local_ip)
