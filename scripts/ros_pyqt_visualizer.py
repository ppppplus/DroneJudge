#!/usr/bin/env python
# -*- coding: utf-8 -*-

import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)

import sys, os
import multiprocessing
from multiprocessing import Event
from PyQt5.QtWidgets import QApplication, QMainWindow, QPushButton, QWidget, QHBoxLayout, QVBoxLayout, QLabel, QGridLayout
from PyQt5.QtCore import QTimer, QTime, Qt
from std_msgs.msg import String
from qt_gui import Ui_MainWindow
import yaml
from sensor_msgs.msg import Image, CompressedImage
from geometry_msgs.msg import PoseStamped
import cv2
from cv_bridge import CvBridge
from PyQt5.QtGui import QImage, QPixmap
import argparse
import rospy
import numpy as np
import random
import math
import signal

color_map = {
    'r': '红',
    'g': '绿',
    'b': '蓝',
}

def translate_color_pair(code):
    if len(code) != 2:
        return code  # fallback

    c1 = color_map.get(code[0], code[0])
    c2 = color_map.get(code[1], code[1])
    return c1 + c2     

# =================== ROS Worker 子进程 =================== #
def ros_worker(master_uri, local_ip, rmtt_name, queue, stop_event):
    """子进程：连接指定 ROS_MASTER_URI，转发消息到队列"""
    os.environ["ROS_MASTER_URI"] = master_uri
    os.environ["ROS_IP"] = local_ip
    rospy.init_node("qt_visualizer_worker", anonymous=True, disable_signals=True)
    print(f"[INFO] ROS_MASTER_URI={master_uri}, ROS_IP={local_ip}, rmtt_name={rmtt_name}")
    def judge_cb(msg):
        queue.put(("judge", msg.data))

    # def image_cb(data):
    #     try:
    #         np_arr = np.fromstring(data.data, np.uint8)
    #         cv_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
    #         cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
    #         queue.put(("image", cv_image))
    #     except Exception as e:
    #         rospy.logerr(f"img convert failed: {e}")
    
    def image_cb(data):
        try:
            np_arr = np.frombuffer(data.data, np.uint8)
            cv_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            if cv_image is None:
                rospy.logwarn("decode failed")
                return

            cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)

            try:
                queue.put_nowait(("image", cv_image))
            except:
                pass  # queue 满
        except Exception as e:
            rospy.logerr(f"img convert failed: {e}")
    
    def pose_cb(msg):
        queue.put(("pose", msg.pose))

    rospy.Subscriber("/judge", String, judge_cb)
    # rospy.Subscriber(f"/{rmtt_name}/image_raw/compressed", CompressedImage, image_cb)
    # rospy.Subscriber(f"/{rmtt_name}/pose", PoseStamped, pose_cb)
    rospy.Subscriber("/front_cam/camera/image/compressed", CompressedImage, image_cb)
    rospy.Subscriber("/ground_truth_to_tf/pose", PoseStamped, pose_cb)

    # rospy.spin()
    rate = rospy.Rate(10)
    try:
        while not rospy.is_shutdown() and not stop_event.is_set():
            rate.sleep()
    except rospy.ROSInterruptException:
        pass
    finally:
        rospy.signal_shutdown("ROS worker exit")
        print("[INFO] ROS worker exited gracefully")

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
            user_data = {
                "ros_master": t.get("ros_master", ""),
                "rmtt_name": t.get("rmtt_name", "")
            }
            self.ui.teamComboBox.addItem(t["name"], user_data)
        self.ui.teamComboBox.currentTextChanged.connect(self.update_team_name)

        # 按钮点击事件绑定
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
        self.light_numbers = set()
        # 记录已点击并计分的红圈编号（字符串）
        self.light_clicked = set()

        # 设置识别判定区（一行：起飞 按钮 + 正确色2 + 识别色2 + 降落按钮）
        self.setup_recog_ball()

        # 初始化穿窗
        self.clicked_window = None
        self.setup_window_buttons()

        # 初始化感应灯九宫格
        self.setup_light_buttons()

        # 定时器：统一刷新 GUI 和 ROS 消息
        self.gui_timer = QTimer()
        self.gui_timer.timeout.connect(self.update_gui)
        self.gui_timer.start(100)

        # ROS Worker 子进程
        self.ros_proc = None
        self.ros_queue = None
        self.ros_stop_event = Event()

        # 初次重置
        self.reset_all()
    
    @staticmethod
    def _quat_to_yaw(q):
        """
        四元数转 yaw
        """
        qx, qy, qz, qw = q.x, q.y, q.z, q.w
        siny_cosp = 2 * (qw*qz + qx*qy)
        cosy_cosp = 1 - 2 * (qy*qy + qz*qz)
        return int(math.degrees(math.atan2(siny_cosp, cosy_cosp)))

    # ---------------- 队伍管理 ---------------- #
    def load_team_list(self):
        team_file = os.path.join(os.path.dirname(__file__), "teams.yaml")
        try:
            with open(team_file, "r", encoding="utf-8") as f:
                config = yaml.safe_load(f)
            return config.get("teams", [])
        except Exception as e:
            print(f"[Error] Load team list failed: {e}")
            return []

    def update_team_name(self, name):
        index = self.ui.teamComboBox.currentIndex()
        data = self.ui.teamComboBox.itemData(index)
        if data:
            new_master = data.get("ros_master")
            rmtt_name = data.get("rmtt_name")
            # print(f"选择队伍: {name}, ROS_MASTER={ros_master}, RMTT={rmtt}")
        # 停掉旧的 worker
        if self.ros_proc:
            print(f"[INFO] Stopping old ROS worker...")
            self.ros_stop_event.set()
            self.ros_proc.join(timeout=1)
            if self.ros_proc.is_alive():
                print("[WARN] ROS worker did not exit, forcing terminate...")
                self.ros_proc.terminate()
                self.ros_proc.join()
            self.ros_proc = None
            if self.ros_queue:
                self.ros_queue.close()
                self.ros_queue = None

        print(f"start new worker of {name}")
        # 启动新的 worker
        self.ros_queue = multiprocessing.Queue()
        self.ros_stop_event = Event()
        self.ros_proc = multiprocessing.Process(
            target=ros_worker,
            args=(new_master, self.local_ip, rmtt_name, self.ros_queue, self.ros_stop_event)
        )
        self.ros_proc.start()

        # 切换队伍时重置
        self.reset_all()

    # ---------------- ROS 消息处理 ---------------- #
    def handle_ros_msg(self, topic, data):
        if topic != "judge":
            return

        msg = data.strip()
        # ---- 颜色判定（例如 "rg","rb"） ----
        if not self.recog_done:
            if len(msg) == 2 and all(c in 'rgb' for c in msg.lower()):
                chinese_name = translate_color_pair(msg.lower())
                self.ui.infoLabel.setText(f"收到识别结果：{chinese_name}")
                self.handle_recog_judge(msg.lower())
                return
            elif msg.startswith("target"):
                self.handle_target_judge(msg)
                return

    def handle_recog_judge(self, payload):
        """
        示例: "rg","rb" 等（两个字符，每个是 r/g/b）
        要求颜色和位置都必须一致才算正确。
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
            # 判断颜色和位置是否匹配
            if str(ch) == correct_chars[i]:
                add_score += 10

        self.score += add_score
        self.recog_done = True
        self.ui.scoreDisplay.setText(str(self.score))
    
    def handle_target_judge(self, data):
        """
        data 可能是 'target1', 'target2', 'target3'
        收到后判断当前位姿是否在对应 target 的范围内
        并把 xyz 打印到打印区
        """
        target_name = data

        # 你的当前位姿
        if self.position is not None:
            x = self.position.x
            y = self.position.y
            z = self.position.z
        else:
            self.ui.infoLabel.setText(
                f"收到 {target_name}，当前位姿无法获取！"
            )
            return

        # 你定义的 target 范围（示例，可按你的场景修改）
        target_ranges = {
            "target1": {"xmin": 0.0, "xmax": 1.0, "ymin": 0.0, "ymax": 1.0, "zmin": 0.0, "zmax": 1.0},
            "target2": {"xmin": 1.0, "xmax": 2.0, "ymin": 0.0, "ymax": 1.0, "zmin": 0.0, "zmax": 1.0},
            "target3": {"xmin": 0.0, "xmax": 1.0, "ymin": 1.0, "ymax": 2.0, "zmin": 0.0, "zmax": 1.0},
        }

        if target_name not in target_ranges:
            self.ui.infoLabel.setText(f"Unkown target: {target_name}")
            return

        r = target_ranges[target_name]

        # 判断是否在范围内
        in_range = (r["xmin"] <= x <= r["xmax"] and
                    r["ymin"] <= y <= r["ymax"] and
                    r["zmin"] <= z <= r["zmax"])

        # 打印到 UI
        self.ui.infoLabel.setText(
            f"收到 {target_name}，当前位姿 = ({x:.3f}, {y:.3f}, {z:.3f})"
        )

    # ---------------- GUI 更新 ---------------- #
    def update_gui(self):
        # 从队列读取 ROS worker 消息
        if self.ros_queue and not self.ros_queue.empty():
            topic, data = self.ros_queue.get()            
            if topic == "image":
                self.update_video_display(data)
            elif topic == "pose":
                self.update_pose(data)
            else:
                self.handle_ros_msg(topic, data)

        # 更新计时器
        if self.match_timer_running:
            self.match_timer = self.match_timer.addMSecs(100)
            self.ui.timerDisplay.setText(self.match_timer.toString("mm:ss.zzz"))

        # 更新分数显示
        self.ui.scoreDisplay.setText(str(self.score))

    def update_video_display(self, frame):
        # 先显示图像
        rgb = frame.copy()  # 深拷贝，确保内存稳定
        if self.position is not None and self.yaw_deg is not None:
            text = f"x={self.position.x:.2f}, y={self.position.y:.2f}, z={self.position.z:.2f}, yaw={self.yaw_deg:d} deg"
            frame_bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            cv2.putText(frame_bgr, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,0,255), 2)  # 红色
            rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        bytes_per_line = ch * w
        q_img = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
        if q_img.isNull():
            print("FAIL: qimage creation failed!")
            return
        self.ui.videoDisplay.setPixmap(QPixmap.fromImage(q_img))

    def update_pose(self, pose):
        self.yaw_deg = self._quat_to_yaw(pose.orientation)
        self.position = pose.position

    def closeEvent(self, event):
        if self.ros_proc:
            self.ros_proc.terminate()
        event.accept()

    # ---------------- 比赛状态控制 ---------------- #
    def start_match_timer(self):
        self.match_timer_running = True
        self.match_timer = QTime(0, 0)
        self.ui.timerStartButton.setEnabled(False)
        self.ui.timerStopButton.setEnabled(True)

    def stop_match_timer(self):
        self.match_timer_running = False
        self.ui.timerStartButton.setEnabled(True)
        self.ui.timerStopButton.setEnabled(False)

    # ---------------- 起飞和降落状态 ---------------- #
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

    # ---------------- 球识别状态 ---------------- #
    def set_button_green(self, btn):
        btn.setStyleSheet(
            "font-size: 18px; padding: 10px; border-radius: 5px; "
            "background-color: #4CAF50; color: white;"
        )

    def setup_recog_ball(self):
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

    # ---------------- 穿窗状态 ---------------- #
    def setup_window_buttons(self):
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
        if index == self.target_window:
            if not self.clicked_window:
                # 如果目标窗户未被点击过，加10分，标为绿色
                self.score += 20
                self.ui.window_buttons[index].setStyleSheet("""
                    QPushButton {
                        background-color: green;
                        border: 2px solid #00cc00;
                        border-radius: 5px;
                    }
                """)
                self.clicked_window = True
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
                self.clicked_window = False
                
            # 更新分数显示
            self.ui.scoreDisplay.setText(str(self.score))

    # ---------------- 感应灯九宫格状态 ---------------- #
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

    def setup_light_buttons(self):
        """绑定每个九宫格按钮的点击事件，并初始化状态"""
        self.num_to_pos = {
            "1": (0, 0), "2": (0, 1), "3": (0, 2),
            "4": (1, 0), "5": (1, 1), "6": (1, 2),
            "7": (2, 0), "8": (2, 1), "9": (2, 2)
        }

        for num, pos in self.num_to_pos.items():
            btn = self.ui.grid_buttons[pos[0]][pos[1]]
            btn.clicked.connect(lambda _, n=num: self.handle_btn_click(n))
            self.set_btn_color_and_text(btn, "#cccccc", "")
            btn.setEnabled(True)
            # btn.setProperty("grid_num", num)
            # btn.setProperty("active", False)

    def handle_btn_click(self, number):
        """ 点击按钮处理函数 """
        pos = self.num_to_pos.get(number)
        if not pos:
            return

        btn = self.ui.grid_buttons[pos[0]][pos[1]]
        if number not in self.light_numbers:
            return 

        if number in self.light_clicked:
            # 已变绿，再点击 → 变红，扣分
            self.set_btn_color_and_text(btn, "#e74c3c", btn.text())
            self.light_clicked.remove(number)
            self.score -= 10
        else:
            # 未点击 → 变绿，加分
            self.set_btn_color_and_text(btn, "#27ae60", btn.text())
            self.light_clicked.add(number)
            self.score += 10

        self.ui.scoreDisplay.setText(str(self.score))

    # ---------------- 重置相关函数 ---------------- #
    def reset_windows(self):
        for idx, window in enumerate(self.ui.window_buttons):
            window.setStyleSheet("""
                    QPushButton {
                        background-color: #87CEEB;
                        border: 2px solid #ADEAEA;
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
        # 随机选 3 个感应灯标记为红色
        try:
            choose = random.sample(list(self.num_to_pos.keys()), 3)
        except Exception:
            choose = []
        self.light_numbers = set(choose)
        self.light_clicked.clear()

        for idx, num in enumerate(choose, start=1):
            pos = self.num_to_pos[num]
            btn = self.ui.grid_buttons[pos[0]][pos[1]]
            self.set_btn_color_and_text(btn, "#e74c3c", str(idx))  # 红色 + 顺序数字
            btn.setEnabled(True)

        # 其他按钮恢复灰色、不可点击
        for num, pos in self.num_to_pos.items():
            if num not in self.light_numbers:
                btn = self.ui.grid_buttons[pos[0]][pos[1]]
                self.set_btn_color_and_text(btn, "#cccccc", "")
                btn.setEnabled(False)

    def reset_all(self):
        # 位姿
        self.position = None
        self.yaw_deg = None
        # 分数与识别记录
        self.score = 0
        self.ui.scoreDisplay.setText("0")
        self.light_numbers.clear()
        self.light_clicked.clear()
        self.clicked_window = None

        # 计时器
        self.match_timer = QTime(0, 0)
        self.match_timer_running = False
        self.ui.timerDisplay.setText("00:00.000")
        self.ui.timerStartButton.setEnabled(True)
        self.ui.timerStopButton.setEnabled(False)

        # 起飞/降落状态恢复
        self.takeoff_done = False
        self.landing_done = False
        
        self.ui.takeoffButton.setEnabled(True)
        self.ui.takeoffButton.setStyleSheet("")
        self.ui.landingButton.setEnabled(True)
        self.ui.landingButton.setStyleSheet("")

        # 识别球状态重置
        self.reset_recog()

        # 穿窗状态恢复
        self.reset_windows()

        # 九宫格感应灯状态重置
        self.reset_lights()        

    def reset_recog(self):
        """
        从 RGB 三色中选择两种作为正确答案（不重复），并填入上排两个圆（self.correct_labels）。
        使用字符 'r','g','b' 存储在属性 color_char 中。
        """
        self.recog_done = False
        choices = random.sample(['r', 'g', 'b'], 2)
        color_map = {'r': '#FF0000', 'g': '#27ae60', 'b': '#3498db'}
        for i, ch in enumerate(choices):
            btn = self.correct_labels[i]
            btn.setStyleSheet(f"background-color: {color_map.get(ch, '#ffffff')}; border-radius: 18px; border: 1px solid #999;")
            btn.setProperty("color_char", ch)

        for btn in self.result_labels:
            btn.setStyleSheet("background-color: #ffffff; border-radius: 18px; border: 1px solid #999;")
            btn.setProperty("color_char", None)

# ---------------- 主入口 ---------------- #
def main(local_ip):
    multiprocessing.set_start_method("spawn")
    app = QApplication(sys.argv)
    window = RosVisualizer(local_ip)
    window.show()

    def handle_exit(*args):
        print("[INFO] Ctrl+C detected, cleaning up...")
        if window.gui_timer.isActive():
            window.gui_timer.stop()
        if window.ros_proc and window.ros_proc.is_alive():
            if hasattr(window, "ros_stop_event"):
                window.ros_stop_event.set()
            window.ros_proc.join(timeout=1)
            if window.ros_proc.is_alive():
                window.ros_proc.terminate()
                window.ros_proc.join()
        if window.ros_queue:
            try:
                while not window.ros_queue.empty():
                    window.ros_queue.get_nowait()
            except:
                pass
            # window.ros_queue.close()
            # window.ros_queue = None
        cv2.destroyAllWindows()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_exit)
    sys.exit(app.exec_())



if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='judge')
    parser.add_argument('--local_ip', type=str, help='local ip')
    args = parser.parse_args()
    main(args.local_ip)
