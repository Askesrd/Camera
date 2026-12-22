# main.py
# 手动定位、Z 扫描、XY 采集和标定共用同一组控件与设备线程。

import json
import sys
import time
import copy
from pathlib import Path

import cv2 as cv
import Calibration as cal
from PyQt5.QtCore import QEvent, QRect, QSignalBlocker, Qt, QTimer, QLockFile, QDir
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
    QFileDialog, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
    QMessageBox, QPushButton, QScrollArea, QSizePolicy, QSpinBox, QVBoxLayout,
    QRubberBand, QSlider, QSplitter, QWidget,
)
from serial.tools import list_ports

from Camera import CameraThread, SAVE_DIR
from Laplacian import LaplacianThread
from Control import (
    ControlThread, MAX_XY_MOVE_MM, MAX_Z_MOVE_STEPS, check_z_target,
)
from G474 import XY_DEFAULT_SPEED_MM_S, XY_MAX_SPEED_MM_S
from Scan import (ScanThread, make_scan_plan, make_fine_source, check_fine_scan,
                  best_focus_point, height_target, make_xy_focus, check_xy_focus, make_xy_job, same_xy_route,
                  check_xy_plan_position, disk_budget, XY_CONTEXT)
from ScanView import ScanPanel, XYRouteView, roi_from_drag, comparison_rect


SETTINGS_PATH = Path(__file__).with_name("settings.json")


class MainWindow(QMainWindow):
    def __init__(self, mode, xy_port="", z_port="", offline=False, xy_backend="asi", z_backend="uno"):
        super().__init__()
        self.offline = offline
        self.camera_thread = CameraThread(mode)
        self.laplacian_thread = LaplacianThread()
        self.control_thread = ControlThread(xy_port, z_port, xy_backend, z_backend)
        self.scan_thread = ScanThread(self.control_thread, self.camera_thread)
        self.scan_active = False
        self.fine_scan_source = None
        self.xy_focus_source = None
        self.height_notice = None
        self.xy_preview_plan = None
        self.xy_route_dialog = None
        self.disk_ok = False
        self.show_xy_result = False
        self.xy_points = {1: [None]*4, 2: [None]*5}
        self.field_rect = self.field_profile = self.field_fit = None
        self.pending_point = self.last_revisit = None
        self.workers_stopping = False
        self.camera_diagnostic_data = {}
        self.current_frame = None
        self.roi = None
        self.roi_start = None
        self.comparison_source = None
        self.last_marks = None
        self.xy_ready = False
        self.z_ready = False
        self.control_busy = True
        self.closing = False
        self.jog_button = None
        self.jog_needs_press = False
        self.motion_buttons = []
        self.axis_inputs = {}
        self.speed_inputs = {}
        self.speed_buttons = {}
        self.exposure_connected = False
        self.exposure_request_id = 0
        self.gain_connected = False
        self.gain_request_id = 0
        self.camera_locked = False
        self.z_snapshot = {}
        self.jog_timer = QTimer(self)
        self.jog_timer.setInterval(80)
        self.jog_timer.timeout.connect(self.keep_jog)

        self.setWindowTitle("显微成像与 XYZ 控制")
        self.resize(1240, 860)
        self.setMinimumSize(960, 640)
        self.page = "z" if offline else "manual"
        self.xy_stage = "area"
        self.range_mode = 0
        self.from_xy = False
        self.setStyleSheet("""
            QMainWindow, QWidget#desk, QWidget#controls, QScrollArea { background: #ffffff; }
            QWidget { color:#213747; font-family:'Microsoft YaHei UI'; font-size:13px; }
            QScrollArea { border:0; }
            QGroupBox { font-weight:bold; margin-top:8px; padding-top:9px;
                        border:0; border-top:1px solid #e0e7ec; }
            QGroupBox::title { subcontrol-origin:margin; left:6px; padding:0 5px; }
            QPushButton, QToolButton { border:1px solid #cdd9df; border-radius:5px;
                                      padding:3px 7px; min-height:21px; background:white; }
            QPushButton:hover, QToolButton:hover { border-color:#068476; color:#006e63; }
            QPushButton:checked, QToolButton:checked, QPushButton:pressed {
                color:#00685e; background:#e2f5f0; border-color:#4da89e; }
            QPushButton[primary="true"] { background:#06796e; color:white; border:0; min-height:28px; }
            QPushButton[primary="true"]:hover { background:#026459; }
            QPushButton[primary="true"]:disabled { background:#dcebe9; color:#486963; }
            QPushButton:disabled, QToolButton:disabled, QCheckBox:disabled { color:#84949f; }
            QDoubleSpinBox, QSpinBox, QLineEdit, QComboBox { min-height:25px;
                background:#f6f8fa; border:1px solid #d9e2e8; border-radius:4px; padding:1px 3px; }
            QAbstractSpinBox QLineEdit { border:none; padding:0; min-height:0; }
            QDoubleSpinBox:disabled, QSpinBox:disabled, QLineEdit:disabled { color:#73838e; }
            QPushButton[tab="true"] { border:0; border-radius:0; padding:8px 15px; }
            QPushButton[tab="true"]:checked { border-bottom:3px solid #07796e; font-weight:bold; }
            QWidget#monitor, QWidget#monitor QLabel { background:#151e24; color:#d5e3eb; }
            QWidget#monitor QPushButton { color:#e2f2f5; background:#223238; border-color:#415358; }
            QWidget#monitor QPushButton:checked { color:#91f3de; background:#214842; }
            QSplitter::handle { background:#dce5e9; }
            QSlider::groove:horizontal { background:#e0e8ec; height:5px; border-radius:2px; }
            QSlider::sub-page:horizontal { background:#06796e; border-radius:2px; }
            QSlider::handle:horizontal { background:#06796e; width:14px; margin:-5px 0; border-radius:7px; }
        """)

        self.video_label = QLabel("等待相机图像")
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setStyleSheet("background: #15191e; color: #d8dee7;")
        self.video_label.setMinimumSize(400, 140)
        # 忽略上一张图片的尺寸建议，缩放窗口时图像区域才不会越撑越大。
        self.video_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.video_label.setMouseTracking(True)
        self.roi_band = QRubberBand(QRubberBand.Rectangle, self.video_label)

        self.status_label = QLabel("控制：正在初始化")
        self.camera_status_label = QLabel("相机：启动中")
        self.info_label = QLabel("相机信息：等待数据")
        self.focus_label = QLabel("等待数据")
        self.focus_label.setAlignment(Qt.AlignCenter)
        self.focus_label.setFixedWidth(82)
        self.focus_label.setStyleSheet("font-weight:bold; color:#91efdc;")
        self.control_label = QLabel("XY：等待连接\nZ：等待连接")
        self.details = QWidget()
        status_layout = QVBoxLayout(self.details)
        status_layout.setContentsMargins(10, 2, 10, 4)
        status_layout.setSpacing(2)
        for label in (self.status_label, self.camera_status_label, self.info_label, self.control_label):
            label.setWordWrap(True)
            label.setTextFormat(Qt.PlainText)
        status_layout.addWidget(self.control_label)
        status_layout.addWidget(self.info_label)
        self.details.hide()

        # 左侧上下箭头、中间可逐位编辑的毫秒数、右侧自动曝光勾选框。
        self.exposure_box = QDoubleSpinBox()
        self.exposure_box.setObjectName("exposureBox")
        self.exposure_box.setDecimals(3)  # 1 微秒 = 0.001 毫秒
        self.exposure_box.setRange(0, 0)
        self.exposure_box.setSpecialValueText("等待相机")
        self.exposure_box.setSuffix(" ms")
        self.exposure_box.setSingleStep(1.0)
        self.exposure_box.setAccelerated(True)
        self.exposure_box.setKeyboardTracking(False)  # 输入途中不提交，也不改变光标位置
        self.exposure_box.setAlignment(Qt.AlignCenter)
        self.exposure_box.setMinimumWidth(148)
        self.exposure_box.setMinimumHeight(34)
        self.exposure_box.setEnabled(False)
        self.exposure_box.setToolTip("单击调整 1 ms，长按加速；直接编辑后按回车或移开焦点应用")
        self.exposure_box.setStyleSheet("""
            QDoubleSpinBox#exposureBox { padding-left: 32px; padding-right: 5px; font-size: 16px; }
            QDoubleSpinBox#exposureBox:disabled { color: #586270; background: #f2f4f7; }
            QDoubleSpinBox#exposureBox::up-button {
                subcontrol-origin: border; subcontrol-position: top left; width: 28px;
            }
            QDoubleSpinBox#exposureBox::down-button {
                subcontrol-origin: border; subcontrol-position: bottom left; width: 28px;
            }
        """)
        self.auto_exposure = QCheckBox("自动曝光")
        self.auto_exposure.setChecked(True)
        self.auto_exposure.setEnabled(False)
        self.auto_exposure.toggled.connect(self.change_exposure)
        self.exposure_box.valueChanged.connect(self.change_exposure)
        camera_group = QGroupBox("相机")
        camera_layout = QGridLayout(camera_group)
        camera_layout.addWidget(self.exposure_box, 0, 0)
        camera_layout.addWidget(self.auto_exposure, 0, 1)

        self.gain_box = QSpinBox()
        self.gain_box.setSuffix(" %")
        self.gain_box.setRange(0, 0)
        self.gain_box.setSpecialValueText("等待相机")
        self.gain_box.setKeyboardTracking(False)
        self.gain_box.setEnabled(False)
        self.gain_box.setToolTip("相机增益百分数，以设备范围和回读为准；关闭自动曝光后可设置")
        self.gain_box.valueChanged.connect(self.change_gain)
        self.camera_diagnostic = QLabel("相机诊断：等待设备；新帧时序未验证")
        self.camera_diagnostic.setTextFormat(Qt.PlainText)
        self.camera_diagnostic.setWordWrap(True)
        camera_layout.addWidget(self.gain_box, 1, 0)
        camera_layout.addWidget(QLabel("增益"), 1, 1)
        status_layout.addWidget(self.camera_diagnostic)

        control_panel = QWidget()
        control_panel.setObjectName("controls")
        controls = QVBoxLayout(control_panel)
        controls.setContentsMargins(6, 8, 6, 8)
        controls.setSpacing(5)
        self.xy_tabs = QWidget()
        tabs = QHBoxLayout(self.xy_tabs)
        tabs.setContentsMargins(5, 2, 5, 2)
        self.btn_corners = QPushButton("四角取区")
        self.btn_route = QPushButton("路线设置")
        for button, stage in ((self.btn_corners, "area"), (self.btn_route, "route")):
            button.setCheckable(True)
            button.clicked.connect(lambda checked, s=stage: self.switch_page("xy", s))
            tabs.addWidget(button)
        controls.addWidget(self.xy_tabs)

        # 参照 ASI Console：八方向长按区，下面分别设置 X/Y 速度。
        xy_group = QGroupBox("XY 长按移动  ·  松开停止")
        xy_layout = QVBoxLayout(xy_group)
        xy_layout.setSpacing(4)
        arrows = QGridLayout()
        for row, column, text, dx, dy in (
            (0, 0, "↖", -1, 1), (0, 1, "↑", 0, 1), (0, 2, "↗", 1, 1),
            (1, 0, "←", -1, 0),                         (1, 2, "→", 1, 0),
            (2, 0, "↙", -1, -1), (2, 1, "↓", 0, -1), (2, 2, "↘", 1, -1),
        ):
            button = QPushButton(text)
            button.setFixedHeight(35)
            button.setStyleSheet("font-size:22px; padding:0;")
            button.setAutoRepeat(False)
            direction = " / ".join(f"{a}{'+' if d > 0 else '−'}" for a, d in (("X", dx), ("Y", dy)) if d)
            button.setToolTip(f"长按 {direction}，松开停止；左 X−，上 Y+")
            button.setAccessibleName(f"长按 {direction}")
            button.setProperty("xy_axes", "".join(a for a, d in zip("XY", (dx, dy)) if d))
            button.pressed.connect(lambda d=(dx, dy), b=button: self.start_jog("XY", d, b))
            button.released.connect(self.end_jog)
            arrows.addWidget(button, row, column)
            self.motion_buttons.append((button, "XY"))
        xy_center = QLabel("XY")
        xy_center.setAlignment(Qt.AlignCenter)
        arrows.addWidget(xy_center, 1, 1)
        xy_layout.addLayout(arrows)
        speed_group = QGroupBox("XY 速度  /  mm/s" + ("  ·  最高 8" if xy_backend == "g474" else ""))
        speeds = QVBoxLayout(speed_group)
        self.speed_readback = QLabel("实读 · 等待设备")
        self.speed_readback.setTextFormat(Qt.PlainText)
        self.speed_readback.setWordWrap(True)
        self.speed_readback.setVisible(xy_backend == "g474")
        speeds.addWidget(self.speed_readback)
        speed_grid = QGridLayout()
        for row, axis in enumerate(("X", "Y")):
            speed = QDoubleSpinBox()
            speed.setDecimals(5)
            speed.setRange(0.00001, 100.0)
            speed.setSingleStep(0.1)
            if xy_backend == "g474":
                speed.setValue(XY_DEFAULT_SPEED_MM_S)
            speed.setToolTip("点击 Set 应用输入值。设备实际速度见状态区的 S 实读。")
            self.speed_inputs[axis] = speed
            set_button = QPushButton("Set")
            self.speed_buttons[axis] = set_button
            set_button.setAccessibleName(f"设置 {axis} 速度")
            set_button.clicked.connect(
                lambda checked=False, a=axis:
                self.control_thread.send_command("speed", a, self.speed_inputs[a].value())
            )
            speed_grid.addWidget(QLabel(axis), row, 0)
            speed_grid.addWidget(speed, row, 1)
            speed_grid.addWidget(set_button, row, 2)
        speeds.addLayout(speed_grid)
        self.btn_xy_defaults = QPushButton("应用默认 · 5 mm/s / 100 ms")
        self.btn_xy_defaults.setVisible(xy_backend == "g474")
        self.btn_xy_defaults.setToolTip("设置并核对 X、Y 两轴的速度和加减速时间")
        self.btn_xy_defaults.clicked.connect(lambda: self.control_thread.send_command("xy_defaults", "XY"))
        speeds.addWidget(self.btn_xy_defaults)
        distance_grid = QGridLayout()
        for row, axis in enumerate(("X", "Y")):
            amount = QDoubleSpinBox()
            amount.setDecimals(4)
            amount.setRange(0.0001, MAX_XY_MOVE_MM)
            amount.setSingleStep(0.1)
            amount.setValue(0.1)
            amount.setAlignment(Qt.AlignCenter)
            amount.setSuffix(" mm")
            self.axis_inputs[axis] = amount
            distance_grid.addWidget(amount, row, 1)
            for column, direction in enumerate((-1, 1), start=1):
                sign = "−" if direction < 0 else "+"
                button = QPushButton(f"{axis}{sign} 单次")
                button.setAccessibleName(f"{axis}{sign} 单次")
                button.setToolTip(f"{axis}{sign} 单次移动")
                button.clicked.connect(
                    lambda checked=False, a=axis, d=direction:
                    self.control_thread.send_command("move", a, d * self.axis_inputs[a].value())
                )
                distance_grid.addWidget(button, row, 0 if direction < 0 else 2)
                self.motion_buttons.append((button, axis))
        xy_layout.addLayout(distance_grid)
        self.btn_xy_check = QPushButton("重新核对 / 重连 XY")
        self.btn_xy_check.clicked.connect(lambda: self.control_thread.send_command("xy_check", "XY"))
        speeds.addWidget(self.btn_xy_check)
        controls.addWidget(xy_group)

        # 两种取点共用手动 XY 和相机。标定有效区与评分 ROI 独立。
        self.field_group = QGroupBox("XY 范围与视野")
        fg = QGridLayout(self.field_group)
        self.area_mode = QComboBox()
        self.area_mode.addItems(["手填扫描范围", "中心准星 · 取样品四角", "标定视野 · 同一特征"])
        self.area_mode.setParent(self.field_group)
        self.area_mode.hide()  # 标定、取角和手填由导航切换，保留原范围状态和校验入口。
        self.field_mag = QLineEdit()
        self.field_mag.setPlaceholderText("当前倍率 / 光路标识")
        self.field_mag.setMaxLength(64)
        fg.addWidget(self.field_mag, 1, 0, 1, 2)
        self.btn_field_box = QPushButton("框选有效区")
        self.btn_field_box.setCheckable(True)
        self.btn_field_box.toggled.connect(self.on_field_box)
        self.btn_field_save = QPushButton("保存标定…")
        self.btn_field_save.clicked.connect(self.save_field)
        fg.addWidget(self.btn_field_box, 2, 0)
        fg.addWidget(self.btn_field_save, 2, 1)
        self.point_buttons = []
        for i in range(5):
            button = QPushButton()
            button.clicked.connect(lambda checked=False, slot=i: self.record_xy_point(slot))
            fg.addWidget(button, 3+i//2, i%2)
            self.point_buttons.append(button)
        self.btn_points_clear = QPushButton("清空取点")
        self.btn_points_clear.clicked.connect(self.clear_points)
        fg.addWidget(self.btn_points_clear, 5, 1)
        self.field_message = QLabel()
        self.field_message.setTextFormat(Qt.PlainText)
        self.field_message.setWordWrap(True)
        fg.addWidget(self.field_message, 6, 0, 1, 2)
        self.btn_field_load = QPushButton("载入标定…")
        self.btn_field_load.clicked.connect(self.load_field)
        self.btn_field_remove = QPushButton("手填步长")
        self.btn_field_remove.clicked.connect(self.remove_field)
        fg.addWidget(self.btn_field_load, 7, 0)
        fg.addWidget(self.btn_field_remove, 7, 1)
        self.field_info = QLabel()
        self.field_info.setWordWrap(True)
        self.field_info.setTextFormat(Qt.PlainText)
        fg.addWidget(self.field_info, 8, 0, 1, 2)
        self.field_confirm = QCheckBox("确认倍率、相机和安装方向")
        fg.addWidget(self.field_confirm, 9, 0, 1, 2)
        self.overlap = QDoubleSpinBox()
        self.overlap.setRange(0, 99.99)
        self.overlap.setValue(50)
        self.overlap.setPrefix("目标重叠  ")
        self.overlap.setSuffix(" %")
        fg.addWidget(self.overlap, 10, 0, 1, 2)
        self.overlap_slider = QSlider(Qt.Horizontal)
        self.overlap_slider.setRange(0, 9999)
        self.overlap_slider.setSingleStep(100)
        self.overlap_slider.setPageStep(500)
        self.overlap_slider.setValue(5000)
        self.overlap_slider.setAccessibleName("目标重叠率")
        self.overlap_slider.valueChanged.connect(lambda value: self.overlap.setValue(value/100))
        self.overlap.valueChanged.connect(lambda value: self.overlap_slider.setValue(round(value*100)))
        fg.addWidget(self.overlap_slider, 11, 0, 1, 2)
        controls.addWidget(self.field_group)

        # Z 保留原来的步数和短段长按，不换算成毫米。
        z_group = QGroupBox("Z 轴  /  G474" if z_backend == "g474" else "Z 轴  /  Arduino")
        z_grid = QGridLayout(z_group)
        amount = QSpinBox()
        amount.setRange(1, MAX_Z_MOVE_STEPS)
        amount.setValue(200)
        amount.setSuffix(" 步")
        self.axis_inputs["Z"] = amount
        z_grid.setColumnStretch(1, 1)
        amount.setAlignment(Qt.AlignCenter)
        z_grid.addWidget(amount, 0, 1)
        z_hold = QHBoxLayout()
        z_grid.addLayout(z_hold, 1, 0, 1, 3)
        for column, direction in enumerate((-1, 1)):
            sign = "−" if direction < 0 else "+"
            step_button = QPushButton(f"Z{sign}")
            step_button.setAccessibleName(f"Z{sign} 单次")
            step_button.clicked.connect(
                lambda checked=False, d=direction:
                self.control_thread.send_command("move", "Z", d * self.axis_inputs["Z"].value())
            )
            hold_button = QPushButton(f"长按 Z{sign}")
            hold_button.setAutoRepeat(False)
            hold_button.setToolTip("松开或移出按钮请求全局停止" if z_backend == "g474"
                                   else "松开或移出按钮停止；Z 需走完当前最多 50 步")
            hold_button.pressed.connect(lambda d=direction, b=hold_button: self.start_jog("Z", d, b))
            hold_button.released.connect(self.end_jog)
            z_grid.addWidget(step_button, 0, column * 2)
            z_hold.addWidget(hold_button)
            self.motion_buttons.extend(((step_button, "Z"), (hold_button, "Z")))
        controls.addWidget(z_group)
        self.reference_group = QGroupBox("软件参考与 A / B")
        z_grid = QGridLayout(self.reference_group)
        self.z_reference_buttons = []
        for column, (text, reset) in enumerate((("确认软件参考", False), ("当前位置设零", True))):
            if z_backend == "g474":
                text = "建立零参考" if not reset else "重设零参考"
            button = QPushButton(text)
            button.setToolTip("人工核对 Z 接线和当前位置后点击；G474 从此处累计为 0，清除旧 A/B；不发脉冲，不是机械回零"
                             if z_backend == "g474" else "仅建立新软件参考并清除 A/B，不发送运动，也不是机械回零")
            button.clicked.connect(lambda checked=False, zero=reset:
                                   self.control_thread.send_command("reference", "Z", zero))
            z_grid.addWidget(button, 3, column)
            self.z_reference_buttons.append(button)
        self.z_reference_label = QLabel("指令累计：等待连接\n软件参考：未确认\nA：未记录\nB：未记录")
        self.z_reference_label.setWordWrap(False)
        self.z_reference_label.setFixedHeight(self.z_reference_label.fontMetrics().lineSpacing() * 4 + 6)
        self.z_reference_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        z_grid.addWidget(self.z_reference_label, 4, 0, 1, 2)
        self.z_mark_buttons, self.z_return_buttons = {}, {}
        for column, mark in enumerate(("A", "B")):
            button = QPushButton("记录 " + mark)
            button.clicked.connect(lambda checked=False, m=mark:
                                   self.control_thread.send_command("mark", "Z", m))
            z_grid.addWidget(button, 5, column)
            self.z_mark_buttons[mark] = button
            button = QPushButton("返回 " + mark)
            button.setToolTip("明确点击后，移动到当前软件参考的指令位置；不补偿反向间隙")
            button.clicked.connect(lambda checked=False, m=mark: self.return_z_mark(m))
            z_grid.addWidget(button, 6, column)
            self.z_return_buttons[mark] = button
        self.btn_z_invalidate = QPushButton("手动移轴 / 失步后使参考失效")
        self.btn_z_invalidate.clicked.connect(lambda:
            self.control_thread.send_command("invalidate", "Z", "操作者报告位置或脉冲配置改变"))
        z_grid.addWidget(self.btn_z_invalidate, 7, 0, 1, 2)
        controls.addWidget(self.reference_group)

        scan_group = QGroupBox("Z 定点扫描")
        scan_grid = QGridLayout(scan_group)
        self.scan_a, self.scan_b = QSpinBox(), QSpinBox()
        for box, prefix in ((self.scan_a, "A  "), (self.scan_b, "B  ")):
            box.setRange(-2147483647, 2147483647)
            box.setPrefix(prefix)
            box.setKeyboardTracking(False)
            box.valueChanged.connect(self.update_scan_plan)
        scan_grid.addWidget(self.scan_a, 0, 0)
        scan_grid.addWidget(self.scan_b, 0, 1)
        self.scan_interval = QSpinBox()
        self.scan_interval.setRange(1, MAX_Z_MOVE_STEPS)
        self.scan_interval.setValue(8)
        self.scan_interval.setSuffix(" 脉冲")
        self.scan_interval.valueChanged.connect(self.update_scan_plan)
        self.scan_settle = QSpinBox()
        self.scan_settle.setRange(0, 60000)
        self.scan_settle.setValue(200)
        self.scan_settle.setSuffix(" ms")
        self.scan_settle.setToolTip("初始试验等待值，需要实机比较；不代表已测得停稳")
        scan_grid.addWidget(QLabel("采样间隔"), 1, 0)
        scan_grid.addWidget(self.scan_interval, 1, 1)
        scan_grid.addWidget(QLabel("停稳等待"), 2, 0)
        scan_grid.addWidget(self.scan_settle, 2, 1)
        self.sample_name = QLineEdit()
        self.sample_name.setPlaceholderText("样品 / 视野名称")
        self.sample_name.setToolTip("用于扫描记录和原图文件名前缀；留空则使用默认编号")
        output_group = QGroupBox("样品与保存目录")
        output_grid = QGridLayout(output_group)
        output_grid.addWidget(self.sample_name, 0, 0, 1, 2)
        self.scan_output = QLineEdit(str(SAVE_DIR))
        self.scan_output.setToolTip("扫描数据目录；每条曲线使用唯一 Run，不覆盖旧数据")
        self.btn_scan_output = QPushButton("目录…")
        self.btn_scan_output.clicked.connect(self.choose_scan_output)
        output_grid.addWidget(self.scan_output, 1, 0)
        output_grid.addWidget(self.btn_scan_output, 1, 1)
        self.btn_roi = QPushButton("框选 ROI")
        self.btn_roi.setCheckable(True)
        self.btn_roi.toggled.connect(self.on_roi_mode)
        self.btn_full_roi = QPushButton("使用全图")
        self.btn_full_roi.clicked.connect(self.use_full_roi)
        self.roi_label = QLabel("ROI：全图")
        self.roi_label.setTextFormat(Qt.PlainText)
        self.roi_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.show_roi = QCheckBox("显示边框")
        self.show_roi.setChecked(True)
        self.show_roi.setToolTip("只隐藏黄色轮廓。扫描仍使用所选区域评分，并保存整幅原图。")
        self.show_roi.toggled.connect(self.refresh_roi)
        self.roi_bar = QWidget()
        roi_layout = QHBoxLayout(self.roi_bar)
        roi_layout.setContentsMargins(12, 4, 12, 4)
        roi_layout.addWidget(QLabel("清晰度评分"))
        roi_layout.addWidget(self.roi_label, 1)
        for widget in (self.btn_roi, self.btn_full_roi, self.show_roi):
            roi_layout.addWidget(widget)
        self.roi_bar.hide()
        self.scan_plan_label = QLabel("等待相机和 A/B")
        self.scan_plan_label.setWordWrap(True)
        self.scan_plan_label.setTextFormat(Qt.PlainText)
        self.scan_plan_label.setFixedHeight(self.scan_plan_label.fontMetrics().lineSpacing() * 4 + 6)
        self.fine_source_widget = QWidget()
        fine_layout = QHBoxLayout(self.fine_source_widget)
        fine_layout.setContentsMargins(0, 0, 0, 0)
        self.fine_source_label = QLabel()
        self.fine_source_label.setTextFormat(Qt.PlainText)
        self.fine_source_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_clear_fine = QPushButton("独立扫描")
        self.btn_clear_fine.setToolTip("清除精扫来源，保留当前输入的参数")
        self.btn_clear_fine.clicked.connect(self.clear_fine_source)
        fine_layout.addWidget(self.fine_source_label, stretch=1)
        fine_layout.addWidget(self.btn_clear_fine)
        self.fine_source_widget.hide()
        scan_grid.addWidget(self.fine_source_widget, 7, 0, 1, 2)
        scan_grid.addWidget(self.scan_plan_label, 8, 0, 1, 2)
        self.btn_scan = QPushButton("开始 Z 扫描")
        self.btn_scan.clicked.connect(self.start_scan)
        self.scan_status = QLabel("扫描：空闲")
        self.scan_status.setWordWrap(True)
        self.scan_status.setTextFormat(Qt.PlainText)
        self.btn_history = QPushButton("历史记录")
        self.btn_history.clicked.connect(self.open_history)
        self.scan_inputs = [self.scan_a, self.scan_b, self.scan_interval, self.scan_settle,
            self.sample_name, self.scan_output, self.btn_scan_output, self.btn_roi,
            self.btn_full_roi, self.btn_clear_fine]
        controls.addWidget(output_group)
        controls.addWidget(scan_group)

        xy_scan_group = QGroupBox("固定 Z · XY 蛇形采集")
        xy_scan_grid = QGridLayout(xy_scan_group)
        self.xy_scan_boxes = {}
        self.xy_input_labels = {}
        for row, (key, title, default) in enumerate((
                ("x_min_mm", "X 最小", 0), ("x_max_mm", "X 最大", 0),
                ("y_min_mm", "Y 最小", 0), ("y_max_mm", "Y 最大", 0),
                ("x_step_mm", "X 步长", 0.1), ("y_step_mm", "Y 步长", 0.1),
                ("xy_tolerance_mm", "位置容差", 0))):
            box = QDoubleSpinBox()
            box.setDecimals(4)
            box.setRange(0.0001 if "step" in key else (0 if "tolerance" in key else -214748.3648),
                         1 if "tolerance" in key else (10 if "step" in key else 214748.3647))
            box.setValue(default)
            box.setSingleStep(0.0001 if "tolerance" in key else 0.1)
            box.setSuffix(" mm")
            box.valueChanged.connect(self.clear_xy_preview)
            self.xy_scan_boxes[key] = box
            self.xy_input_labels[key] = QLabel(title)
            xy_scan_grid.addWidget(self.xy_input_labels[key], row, 0)
            xy_scan_grid.addWidget(box, row, 1)
        self.xy_scan_boxes["xy_tolerance_mm"].setToolTip("需按实机回读表现设置；0 表示严格相等，不是已标定精度")
        self.xy_settle = QSpinBox()
        self.xy_settle.setRange(0, 60000)
        self.xy_settle.setValue(200)
        self.xy_settle.setSuffix(" ms")
        self.xy_settle.valueChanged.connect(self.clear_xy_preview)
        xy_scan_grid.addWidget(QLabel("停稳等待"), 7, 0)
        xy_scan_grid.addWidget(self.xy_settle, 7, 1)
        self.btn_xy_best = QPushButton("选峰值")
        self.btn_xy_best.setToolTip("只选中有效最高分点，也可手动选其他点")
        self.btn_xy_best.clicked.connect(self.select_best_z)
        self.btn_xy_focus = QPushButton("确认用于 XY")
        self.btn_xy_focus.clicked.connect(self.confirm_fixed_z)
        self.focus_group = QGroupBox("XY 采集高度 · Z 指令脉冲")
        focus_grid = QGridLayout(self.focus_group)
        self.xy_focus_label = QLabel()
        self.xy_focus_label.setWordWrap(True)
        self.xy_focus_label.setTextFormat(Qt.PlainText)
        self.btn_to_z = QPushButton("去 Z 扫描选点")
        self.btn_to_z.clicked.connect(lambda: self.switch_page("z", "focus"))
        self.btn_current_z = QPushButton("使用当前 Z")
        self.btn_current_z.setToolTip("记录当前已确认的指令累计，不发运动，无需 A/B")
        self.btn_current_z.clicked.connect(self.use_current_z)
        self.z_input = QLineEdit()
        self.z_input.setPlaceholderText("有符号整数脉冲")
        self.z_input.setMaxLength(20)
        self.z_input.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_input_z = QPushButton("移动到此高度")
        self.btn_input_z.clicked.connect(lambda: self.return_selected_point(entered=True))
        self.btn_accept_z = QPushButton("已核对画面，确认用于 XY")
        self.btn_accept_z.clicked.connect(self.confirm_fixed_z)
        focus_grid.addWidget(self.btn_current_z, 0, 0)
        focus_grid.addWidget(self.btn_to_z, 0, 1)
        focus_grid.addWidget(self.z_input, 1, 0)
        focus_grid.addWidget(self.btn_input_z, 1, 1)
        focus_grid.addWidget(self.xy_focus_label, 2, 0, 1, 2)
        focus_grid.addWidget(self.btn_accept_z, 3, 0, 1, 2)
        focus_grid.setColumnStretch(0, 1)
        focus_grid.setColumnStretch(1, 1)
        self.btn_range_mode = QPushButton("手填扫描范围")
        self.btn_range_mode.clicked.connect(self.toggle_range_mode)
        controls.insertWidget(3, self.btn_range_mode)
        controls.insertWidget(4, self.focus_group)
        self.btn_xy_preview = QPushButton("刷新路线与磁盘")
        self.btn_xy_preview.clicked.connect(self.preview_xy_route)
        self.btn_xy_results = QPushButton("采集结果")
        self.btn_xy_results.clicked.connect(self.toggle_xy_results)
        self.first_confirm = QCheckBox("已核对到首点全程及容差")
        self.first_confirm.setToolTip("已检查从当前位置到首点的全部分段路径及本轮位置容差")
        self.first_confirm.toggled.connect(self.update_xy_controls)
        self.btn_xy_first = QPushButton("前往首点")
        self.btn_xy_first.clicked.connect(self.start_xy_first)
        self.xy_range_confirm = QCheckBox("已确认区域、路径和本轮容差")
        self.xy_range_confirm.setToolTip("矩形内及到首点路径须可用；容差和停稳是试采设置，待实测")
        self.xy_range_confirm.toggled.connect(self.update_xy_controls)
        self.btn_xy_scan = QPushButton("开始 XY 蛇形采集")
        self.btn_xy_scan.clicked.connect(self.start_xy_scan)
        self.route_estimate = QLabel()
        self.route_estimate.setWordWrap(True)
        self.route_estimate.setTextFormat(Qt.PlainText)
        self.route_estimate.setStyleSheet("color:#006b61;")
        xy_scan_grid.addWidget(self.route_estimate, 9, 0, 1, 2)
        self.disk_label = QLabel()
        self.disk_label.setWordWrap(True)
        self.disk_label.setTextFormat(Qt.PlainText)
        self.disk_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.path_label = QLabel()
        self.path_label.setWordWrap(True)
        self.path_label.setTextFormat(Qt.PlainText)
        controls.addWidget(xy_scan_group)

        self.btn_position = QPushButton("刷新 XY 状态与位置" if xy_backend == "g474" else "刷新 XY 位置")
        self.btn_position.clicked.connect(lambda: self.control_thread.send_command("position"))
        self.motion_buttons.append((self.btn_position, "X"))
        speeds.addWidget(self.btn_position)
        controls.addWidget(camera_group)
        controls.addWidget(speed_group)
        self.btn_stop = QPushButton("■  停止   Esc")
        self.btn_stop.setStyleSheet("background:#fff1f0; color:#aa2934; font-weight:bold; border:1px solid #e8b7ba;")
        self.btn_stop.setMinimumHeight(34)
        self.btn_stop.clicked.connect(self.stop_movement)


        capture_group = QGroupBox("图像采集")
        capture_grid = QGridLayout(capture_group)
        self.btn_save = QPushButton("保存一张")
        self.btn_record_start = QPushButton("开始录像")
        self.btn_record_stop = QPushButton("停止录像")
        self.btn_auto = QPushButton("自动截图")
        for index, (button, command) in enumerate((
            (self.btn_save, "save"), (self.btn_record_start, "record_start"),
            (self.btn_auto, "auto"), (self.btn_record_stop, "record_stop"),
        )):
            button.clicked.connect(lambda checked=False, c=command: self.send_text(c))
            capture_grid.addWidget(button, index // 2, index % 2)
        controls.addWidget(capture_group)
        self.btn_quit = QPushButton("退出")
        self.btn_quit.clicked.connect(self.close)
        controls.addStretch()
        self.manual_groups = (camera_group, speed_group, capture_group)
        self.xy_group, self.z_group = xy_group, z_group
        self.output_group, self.scan_group, self.xy_scan_group = output_group, scan_group, xy_scan_group
        for button in (self.btn_scan, self.btn_xy_scan, self.btn_xy_focus, self.btn_to_z):
            button.setProperty("primary", True)

        # 左侧允许滚动，较小屏幕仍能访问采集和退出按钮。
        control_scroll = QScrollArea()
        self.control_scroll = control_scroll
        control_scroll.setWidgetResizable(True)
        control_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        for box in (self.scan_a, self.scan_b, *self.axis_inputs.values(), *self.speed_inputs.values(),
                    *self.xy_scan_boxes.values(), self.scan_interval, self.scan_settle, self.scan_output):
            box.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        scan_grid.setColumnStretch(0, 1)
        scan_grid.setColumnStretch(1, 1)
        xy_scan_grid.setColumnStretch(1, 1)
        distance_grid.setColumnStretch(1, 1)
        speed_grid.setColumnStretch(1, 1)
        output_grid.setColumnStretch(0, 1)
        for group in control_panel.findChildren(QGroupBox):
            group.layout().setContentsMargins(9, 8, 9, 7)
            group.layout().setSpacing(5)
        control_scroll.setFixedWidth(296)
        control_scroll.setWidget(control_panel)

        # 顶栏和停止按钮在滚动区外。所有页面共享同一幅实时图像。
        central = QWidget()
        central.setObjectName("desk")
        layout = QVBoxLayout(central)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        header = QWidget()
        header.setObjectName("nav")
        header.setStyleSheet("QWidget#nav { border-bottom:1px solid #dce4ea; }")
        top = QHBoxLayout(header)
        top.setContentsMargins(14, 6, 14, 6)
        title = QLabel("显微采集" if not offline else "离线浏览")
        title.setStyleSheet("font-size:16px; font-weight:bold; color:#066b62; padding-right:14px;")
        top.addWidget(title)
        self.pages = {}
        for key, text in (("manual", "手动定位"), ("z", "Z 扫描"), ("xy", "XY 采集"), ("cal", "视野标定")):
            if key == "cal":
                top.addStretch()
                self.roi_menu = QPushButton("ROI · 全图")
                self.roi_menu.setCheckable(True)
                self.roi_menu.setMinimumWidth(116)
                self.roi_menu.toggled.connect(self.roi_bar.setVisible)
                self.roi_menu.toggled.connect(lambda visible: self.btn_roi.setChecked(False) if not visible else None)
                top.addWidget(self.roi_menu)
            button = QPushButton(text)
            button.setCheckable(True)
            button.setProperty("tab", key != "cal")
            button.clicked.connect(lambda checked, k=key: self.switch_page(k))
            self.pages[key] = button
            top.addWidget(button)
        top.addWidget(self.btn_history)
        top.addWidget(self.btn_stop)
        layout.addWidget(header)
        layout.addWidget(self.roi_bar)

        body = QHBoxLayout()
        body.setSpacing(0)
        sidebar = QVBoxLayout()
        sidebar.setSpacing(0)
        sidebar.addWidget(control_scroll, 1)
        # 小屏幕只滚动设置项，启动与路径确认始终在视野内。
        self.launch = QWidget()
        launch = QVBoxLayout(self.launch)
        launch.setContentsMargins(10, 5, 10, 8)
        launch.addWidget(self.btn_scan)
        refresh = QHBoxLayout()
        refresh.addWidget(self.btn_xy_preview)
        refresh.addWidget(self.btn_xy_results)
        launch.addLayout(refresh)
        launch.addWidget(self.disk_label)
        launch.addWidget(self.path_label)
        first_row = QHBoxLayout()
        first_row.addWidget(self.first_confirm)
        first_row.addWidget(self.btn_xy_first)
        launch.addLayout(first_row)
        launch.addWidget(self.xy_range_confirm)
        launch.addWidget(self.btn_xy_scan)
        sidebar.addWidget(self.launch)
        body.addLayout(sidebar)
        right = QVBoxLayout()
        right.setSpacing(0)
        body.addLayout(right, 1)
        layout.addLayout(body, 1)
        self.monitor = QWidget()
        self.monitor.setObjectName("monitor")
        preview = QVBoxLayout(self.monitor)
        preview.setContentsMargins(0, 0, 0, 0)
        preview.setSpacing(0)
        bar = QHBoxLayout()
        bar.setSpacing(10)
        bar.setContentsMargins(12, 4, 8, 4)
        self.live_caption = QLabel("实时预览")
        bar.addWidget(self.live_caption)
        self.camera_status_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.camera_status_label.setMaximumHeight(42)
        bar.addWidget(self.camera_status_label, 1)
        bar.addWidget(QLabel("Laplacian"))
        bar.addWidget(self.focus_label)
        self.btn_compare = QPushButton("局部对照")
        self.btn_compare.setCheckable(True)
        self.btn_compare.setChecked(True)
        self.btn_picture = QPushButton("放大画面")
        self.btn_picture.setCheckable(True)
        self.btn_footprint = QPushButton("有效画幅")
        self.btn_footprint.setCheckable(True)
        self.btn_footprint.setToolTip("青框为已确认的标定有效区，黄色 ROI 另行控制")
        self.btn_footprint.toggled.connect(self.refresh_roi)
        for button in (self.btn_footprint, self.btn_compare, self.btn_picture):
            bar.addWidget(button)
        preview.addLayout(bar)
        pictures = QHBoxLayout()
        pictures.setSpacing(0)
        pictures.addWidget(self.video_label, 4)
        self.compare = QWidget()
        self.compare.setMinimumWidth(164)
        self.compare.setMaximumWidth(320)
        comparison = QVBoxLayout(self.compare)
        comparison.setContentsMargins(8, 4, 8, 8)
        self.live_crop, self.saved_crop = QLabel(), QLabel()
        self.live_z, self.saved_z = QLabel("当前画面"), QLabel("选点 · 静态")
        for caption, image in ((self.live_z, self.live_crop), (self.saved_z, self.saved_crop)):
            image.setAlignment(Qt.AlignCenter)
            image.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
            image.setWordWrap(True)
            image.setTextFormat(Qt.PlainText)
            image.setStyleSheet("background:#202d35; color:#c8dadd;")
            caption.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            comparison.addWidget(caption)
            comparison.addWidget(image, 1)
        pictures.addWidget(self.compare, 1)
        preview.addLayout(pictures, 1)

        self.scan_panel = ScanPanel()
        panel = self.scan_panel
        panel.layout_box.setCurrentIndex(1)
        panel.btn_history.hide()
        panel.selection_changed.connect(self.update_record_actions)
        panel.selection_changed.connect(self.update_xy_controls)
        panel.selection_changed.connect(self.update_comparison)
        panel.btn_revisit.setText("移动到此高度")
        panel.btn_revisit.clicked.connect(lambda: self.return_selected_point())
        panel.btn_fine_scan.clicked.connect(self.prepare_fine_scan)
        panel.actions.insertWidget(0, self.btn_xy_best)
        panel.actions.insertWidget(2, self.btn_xy_focus)
        panel.btn_expand.toggled.connect(self.show_workspace)
        self.btn_compare.toggled.connect(self.show_workspace)
        self.btn_picture.toggled.connect(self.show_workspace)
        self.image_splitter = QSplitter(Qt.Vertical)
        self.image_splitter.setChildrenCollapsible(False)
        self.image_splitter.addWidget(self.monitor)
        self.image_splitter.addWidget(panel)
        self.image_splitter.setSizes([430, 310])
        panel.setMinimumHeight(304)
        self.image_splitter.setHandleWidth(5)
        right.addWidget(self.image_splitter, 1)
        right.addWidget(self.details)

        footer = QWidget()
        footer.setStyleSheet("QWidget#foot { background:#f3f7fa; border-top:1px solid #dce4ea; }")
        footer.setObjectName("foot")
        bottom = QHBoxLayout(footer)
        bottom.setContentsMargins(9, 4, 10, 4)
        self.btn_details = QPushButton("设备状态")
        self.btn_details.setCheckable(True)
        self.btn_details.toggled.connect(self.details.setVisible)
        self.coordinates = QLabel("XY 未读取　 Z 未确认")
        self.coordinates.setMinimumWidth(256)
        self.coordinates.setToolTip("XY 为最近一次双轴回读，Z 为指令累计，非实测位置")
        bottom.addWidget(self.btn_details)
        bottom.addWidget(self.coordinates)
        messages = QVBoxLayout()
        messages.setSpacing(1)
        for label in (self.status_label, self.scan_status):
            label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            messages.addWidget(label)
        self.scan_status.setStyleSheet("color:#036c63;")
        bottom.addLayout(messages, 1)
        bottom.addWidget(self.btn_quit)
        layout.addWidget(footer)
        self.setCentralWidget(central)
        if offline:
            for widget in (self.roi_menu, self.pages["manual"], self.pages["cal"], self.pages["xy"],
                           self.btn_stop, self.btn_details, self.coordinates, control_scroll):
                widget.hide()
            panel.btn_gallery.setChecked(True)

        # GUI 定时取最新图，不让全分辨率图像在 Qt 事件队列中排成长队。
        self.preview_timer = QTimer(self)
        self.preview_timer.setInterval(33)
        self.preview_timer.timeout.connect(self.refresh_preview)
        self.preview_timer.start()
        self.camera_thread.text_ready.connect(self.camera_status_label.setText)
        self.camera_thread.info_ready.connect(self.on_info)
        self.camera_thread.exposure_ready.connect(self.on_exposure)
        self.camera_thread.gain_ready.connect(self.on_gain)
        self.camera_thread.diagnostic_ready.connect(self.on_diagnostic)
        self.camera_thread.capture_lock_changed.connect(self.on_capture_lock)
        self.camera_thread.finished.connect(self.on_camera_stopped)
        self.laplacian_thread.focus_score_ready.connect(self.on_focus_score)
        self.laplacian_thread.text_ready.connect(self.camera_status_label.setText)
        self.control_thread.text_ready.connect(self.on_text)
        self.control_thread.info_ready.connect(self.control_label.setText)
        self.control_thread.busy_changed.connect(self.update_controls)
        self.control_thread.connection_ready.connect(self.on_connections)
        self.control_thread.speed_ready.connect(self.on_speed)
        self.control_thread.position_ready.connect(self.on_z_position)
        self.control_thread.result_ready.connect(self.on_motion_result)
        self.scan_thread.state_changed.connect(self.on_scan_state)
        self.scan_thread.prepared.connect(self.on_scan_prepared)
        self.scan_thread.sample_ready.connect(self.scan_panel.add_sample)
        self.scan_thread.task_result.connect(self.on_scan_result)
        self.scan_thread.finished.connect(self.on_scan_stopped)

        self.area_mode.currentIndexChanged.connect(self.change_area_mode)
        self.field_mag.textChanged.connect(self.change_magnification)
        self.field_confirm.toggled.connect(self.clear_xy_preview)
        self.overlap.valueChanged.connect(self.clear_xy_preview)
        self.scan_output.textChanged.connect(self.clear_xy_preview)
        self.sample_name.textChanged.connect(self.sample_changed)
        self.z_input.textChanged.connect(self.update_xy_controls)
        self.estimate_timer = QTimer(self)
        self.estimate_timer.setSingleShot(True)
        self.estimate_timer.setInterval(125)
        self.estimate_timer.timeout.connect(self.estimate_xy)
        self.space_timer = QTimer(self)
        self.space_timer.setInterval(4000)
        self.space_timer.timeout.connect(self.refresh_disk)
        self.show_workspace()

        QApplication.instance().installEventFilter(self)
        self.update_controls(True)
        if offline:
            self.control_busy = False
            self.status_label.setText("控制：离线浏览")
            self.camera_status_label.setText("相机：离线浏览")
            self.info_label.setText("历史数据仅供查看；当前未连接设备")
            self.control_label.setText("XY / Z：未连接")
            self.video_label.setText("离线浏览 · 实时相机未启动")
            self.video_label.hide()
            self.scan_panel.btn_expand.hide()
            for button in (self.btn_save, self.btn_record_start, self.btn_record_stop, self.btn_auto):
                button.setEnabled(False)
            self.scan_panel.show()
        else:
            self.camera_thread.start()
            self.laplacian_thread.start()
            self.control_thread.start()

    def switch_page(self, page, stage=None):
        # 切换时绝不补发运动。正在取点或扫描时先留在原页等收尾。
        if self.scan_active or self.pending_point or self.closing or self.offline:
            self.show_workspace()
            return
        self.end_jog()
        self.btn_roi.setChecked(False)
        self.btn_field_box.setChecked(False)
        self.scan_panel.btn_expand.setChecked(False)
        self.btn_picture.setChecked(False)
        if self.page != "z" or page != "z":
            self.from_xy = stage == "focus"
        self.page = page
        if page == "xy" and stage:
            self.xy_stage = stage
        if page == "cal":
            self.area_mode.setCurrentIndex(2)
        elif page == "xy" and self.xy_stage == "area":
            self.area_mode.setCurrentIndex(1)
        elif self.area_mode.currentIndex() == 2:
            self.area_mode.setCurrentIndex(self.range_mode)
            self.page = page
        if page == "z" and isinstance(self.scan_panel.curve, XYRouteView):
            for rid in self.scan_panel.run_order:
                if self.scan_panel.runs[rid]["run"].get("scan_kind", "z") == "z":
                    self.scan_panel.activate_run(rid)
                    break
        self.control_scroll.verticalScrollBar().setValue(0)
        self.show_workspace()
        self.update_scan_plan()
        if self.page == "xy" and self.xy_stage == "route" and not self.show_xy_result:
            self.estimate_timer.start()  # 其他页面修改曝光后，更新估时。

    def toggle_range_mode(self):
        manual = self.area_mode.currentIndex() != 0
        self.xy_stage = "route" if manual else "area"
        self.area_mode.setCurrentIndex(0 if manual else 1)

    def show_workspace(self):
        manual, z = self.page == "manual", self.page == "z"
        xy, calibration = self.page == "xy", self.page == "cal"
        area = xy and self.xy_stage == "area"
        route = xy and not area
        panel = self.scan_panel
        for key, button in self.pages.items():
            button.setChecked(self.page == key)
        self.xy_tabs.setVisible(xy)
        self.btn_corners.setChecked(area)
        self.btn_route.setChecked(route)
        for group in self.manual_groups:
            group.setVisible(manual)
        self.xy_group.setVisible(manual or area or calibration)
        self.z_group.setVisible(manual or z)
        self.reference_group.setVisible(z)
        self.scan_group.setVisible(z)
        self.launch.setVisible((z or route) and not self.offline)
        self.btn_scan.setVisible(z)
        for widget in (self.btn_xy_preview, self.disk_label, self.path_label,
                       self.xy_range_confirm, self.btn_xy_scan):
            widget.setVisible(route)
        self.output_group.setVisible(z or route)
        self.field_group.setVisible(xy or calibration)
        self.field_group.setTitle("同一特征 · 四角与中心" if calibration else "样品四角" if area else "范围与标定")
        self.btn_range_mode.setVisible(xy)
        self.btn_range_mode.setText("手填扫描范围" if self.area_mode.currentIndex() else "改用四角取区")
        self.focus_group.setVisible(xy)
        self.xy_scan_group.setVisible(route)
        self.btn_xy_focus.setVisible(z and not self.offline)
        self.btn_xy_best.setVisible(z and not self.offline)
        self.btn_picture.setVisible(z or route)
        self.btn_picture.setText("恢复布局" if self.btn_picture.isChecked() else "放大画面")
        self.btn_compare.setVisible(z)
        self.btn_footprint.setVisible(xy and self.field_profile is not None)
        expanded = panel.btn_expand.isChecked() or self.offline
        self.video_label.setHidden(expanded)
        self.monitor.setHidden(expanded)
        self.compare.setVisible(z and self.btn_compare.isChecked() and not expanded)
        self.live_caption.setText("对准同一特征" if calibration else "中心取角" if area else "实时预览")
        if not route or not isinstance(panel.curve, XYRouteView):
            self.show_xy_result = False
        preview = self.xy_route_dialog
        previewing = route and self.xy_preview_plan is not None and not self.scan_active and not self.show_xy_result
        if preview is not None:
            preview.setVisible(previewing and not self.btn_picture.isChecked())
        xy_run = isinstance(panel.curve, XYRouteView)
        results = self.offline or z or (route and xy_run and not previewing)
        panel.setVisible(results and not self.btn_picture.isChecked())
        if route and not self.scan_active:
            if not self.show_xy_result and not self.xy_preview_plan:
                self.estimate_timer.start()
            self.space_timer.start()
        else:
            self.space_timer.stop()
        self.show_points()
        self.comparison_source = None
        self.update_comparison()
        self.update_xy_controls()

    def refresh_roi(self):
        if self.roi is None:
            text = "全图"
        else:
            text = "框已隐藏" if not self.show_roi.isChecked() else "已框选"
        self.roi_menu.setText("ROI · " + text)
        self.roi_menu.setToolTip(self.roi_label.text() + "\n边框显隐不改变评分区域")
        if self.current_frame is not None:
            self.on_frame(self.current_frame)

    def update_comparison(self):
        # 两边始终使用所选 Run 的同一块原图像素；全图评分时仅放大中心作观察。
        panel = self.scan_panel
        entry = panel.runs.get(panel.active_run_id)
        if self.compare.isHidden():
            return
        source = (panel.active_run_id, panel.image_generation, panel.history_crop is not None,
                  panel.history_image.text(), self.saved_crop.size())
        if source == self.comparison_source:
            return
        self.comparison_source = source
        self.saved_crop.clear()
        self.live_crop.clear()
        self.saved_z.setText("选点 · 静态")
        self.live_z.setText("当前画面")
        record = panel.records.get(panel.selected_sample_id)
        if not entry or not record or isinstance(panel.curve, XYRouteView):
            self.saved_crop.setText("点选曲线查看")
        else:
            self.saved_z.setText(f"选点  {record['target_steps']:+d} · 静态")
            if panel.history_crop is not None:
                self.saved_crop.setPixmap(QPixmap.fromImage(panel.history_crop).scaled(
                    self.saved_crop.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
            else:
                self.saved_crop.setText(panel.history_image.text() or "等待原图")
        if self.current_frame is not None:
            self.on_frame(self.current_frame)


    def send_text(self, text):
        self.camera_thread.send_text(text)

    def on_text(self, text):
        self.status_label.setText("控制：" + text)

    def on_info(self, text):
        self.info_label.setText(text)

    def on_exposure(self, request_id, auto, milliseconds, minimum, maximum):
        # 丢弃较早请求的回读，避免快速切换时旧状态把新选择覆盖。
        if self.closing or request_id < self.exposure_request_id:
            return
        first_read = not self.exposure_connected
        previous = self.exposure_box.value()
        self.exposure_connected = True
        with QSignalBlocker(self.auto_exposure), QSignalBlocker(self.exposure_box):
            self.auto_exposure.setChecked(auto)
            if first_read:
                self.exposure_box.setSpecialValueText("")
                self.exposure_box.setRange(minimum, maximum)
            # 手动编辑期间保留文字、选区和光标；回车/失焦时才提交。
            if auto or first_read or not self.exposure_box.hasFocus():
                self.exposure_box.setValue(milliseconds)
        if (previous != self.exposure_box.value() and self.page == "xy" and self.xy_stage == "route"
                and not self.estimate_timer.isActive()):
            self.estimate_timer.start()
        unlocked = not self.camera_locked and not self.scan_active
        self.auto_exposure.setEnabled(unlocked)
        self.exposure_box.setEnabled(not auto and unlocked)
        self.gain_box.setEnabled(self.gain_connected and not auto and unlocked)

    def change_exposure(self):
        if not self.exposure_connected or self.closing or self.camera_locked or self.scan_active:
            return
        auto = self.auto_exposure.isChecked()
        self.exposure_box.setEnabled(not auto)
        self.gain_box.setEnabled(self.gain_connected and not auto and not self.camera_locked)
        self.exposure_request_id = self.camera_thread.set_exposure(auto, self.exposure_box.value())

    def on_gain(self, request_id, percent, minimum, maximum):
        if self.closing or request_id < self.gain_request_id:
            return
        self.gain_connected = True
        with QSignalBlocker(self.gain_box):
            self.gain_box.setSpecialValueText("")
            self.gain_box.setRange(minimum, maximum)
            if not self.gain_box.hasFocus():
                self.gain_box.setValue(percent)
        self.gain_box.setEnabled(not self.auto_exposure.isChecked() and not self.camera_locked and not self.scan_active)

    def change_gain(self):
        if self.gain_connected and not self.closing and not self.camera_locked and not self.scan_active:
            self.gain_request_id = self.camera_thread.set_gain(self.gain_box.value())

    def on_diagnostic(self, diagnostic):
        if any(self.camera_diagnostic_data.get(k) != diagnostic.get(k) for k in
               ("camera_stream_id", "camera_id", "camera_model", "mode", "pixel_format", "width", "height")):
            self.field_rect = None
            self.current_frame = None
            self.btn_roi.setChecked(False)
            self.btn_field_box.setChecked(False)
            self.live_crop.setText("等待新画面")
            self.video_label.setText("等待相机图像")
            if self.roi and self.camera_diagnostic_data:
                self.roi = None
                self.roi_label.setText("ROI：全图（相机或模式已改变）")
                self.refresh_roi()
            self.invalidate_points("相机连接或模式改变，请重新取点")
            self.field_confirm.setChecked(False)
            self.clear_xy_preview()
        self.camera_diagnostic_data = copy.deepcopy(diagnostic)
        trigger = "支持软件触发能力位" if diagnostic.get("software_trigger_supported") else "未报告软件触发能力"
        api = diagnostic.get("frame_info_api") or "等待帧信息"
        freshness = "自动连续采集 · 时序未实测" if diagnostic.get("freshness_method") == "continuous_unverified" else "连续预览 · 时序未验证"
        self.camera_diagnostic.setText(f"{diagnostic.get('camera_model', '未知型号')} · {api} · {freshness}")
        self.camera_diagnostic.setToolTip(
            f"设备 ID：{diagnostic.get('camera_id')}\nSDK：{diagnostic.get('sdk_version')}\n{trigger}\n"
            f"帧序号有效：{diagnostic.get('seq_valid')}；设备时间戳有效：{diagnostic.get('timestamp_valid')}\n"
            f"本次连接环境：{diagnostic.get('camera_environment_id')}\n"
            "扫描自动清缓存并按曝光估算等待；估算等待不是实测的新帧时序保证。"
        )
        self.update_scan_plan()

    def on_capture_lock(self, locked):
        self.camera_locked = locked
        locked = locked or self.scan_active
        self.auto_exposure.setEnabled(self.exposure_connected and not locked and not self.closing)
        self.exposure_box.setEnabled(self.exposure_connected and not self.auto_exposure.isChecked()
                                     and not locked and not self.closing)
        self.gain_box.setEnabled(self.gain_connected and not self.auto_exposure.isChecked()
                                 and not locked and not self.closing)
        for button in (self.btn_save, self.btn_record_start, self.btn_record_stop, self.btn_auto):
            button.setEnabled(not locked and not self.closing)

    def on_camera_stopped(self):
        self.invalidate_points("相机已停止，请重新取点")
        self.field_confirm.setChecked(False)
        self.current_frame = None
        self.live_crop.setText("相机已停止")
        self.video_label.setText("相机已停止")
        self.btn_roi.setChecked(False)
        self.btn_field_box.setChecked(False)
        self.exposure_connected = False
        self.auto_exposure.setEnabled(False)
        self.exposure_box.setEnabled(False)
        self.gain_connected = False
        self.gain_box.setEnabled(False)
        if self.scan_active:
            self.scan_thread.cancel_task()
        self.update_scan_plan()

    def on_z_position(self, position):
        if position.get("state_monotonic_ns", 0) < self.z_snapshot.get("state_monotonic_ns", 0):
            return
        if self.z_snapshot and (any(self.z_snapshot.get(k) != position.get(k) for k in
                ("xy_connection_id", "xy_coordinate_id", "xy_session"))
                or not position.get("motion_busy") and not position.get("xy_ready")):
            self.invalidate_points("XY 连接、坐标系或就绪状态改变，请重新取点")
            self.field_confirm.setChecked(False)
        # 换视野只使旧路线失效。高度另核对参考、计数和连接，不依赖取角顺序。
        if not position.get("motion_busy"):
            source = self.xy_focus_source or self.last_revisit
            if source:
                try:
                    check_xy_focus(source, position, self.sample_name.text().strip(), pending=True)
                except (ValueError, TypeError, KeyError):
                    self.clear_height()
        self.z_snapshot = position
        profile = position.get("xy_profile")
        if profile:
            actual = "    ".join(f"{a} {profile[f'V{a}_MM_S']:.6f}" for a in "XY")
            disabled = [a for a in "XY" if not profile[f"RS_{a}"] & 2]
            state = "、".join(disabled) + " 失能" if disabled else "双轴使能"
            self.speed_readback.setText(f"实读  {actual}\nAC {profile['AC_X_MS']} / {profile['AC_Y_MS']} ms · {state}")
        else:
            self.speed_readback.setText("实读 · 未核对，请查看设备状态")
        known = position["z_position_valid"]
        reference = "已确认" if position["z_reference_confirmed"] else "未确认"
        steps = f"{position['z_command_steps']:+d} 步" if known else "未知"
        marks = position["marks"]
        if marks != self.last_marks:
            self.last_marks = dict(marks)
            self.scan_a.setValue(marks.get("A", 0))
            self.scan_b.setValue(marks.get("B", 0))
        self.z_reference_label.setText(f"指令累计：{steps}\n软件参考：{reference}\n"
                                      f"A：{marks.get('A', '未记录')}\nB：{marks.get('B', '未记录')}")
        xy = position.get("xy_position_mm")
        coords = f"X {xy['x_mm']:.4f}   Y {xy['y_mm']:.4f} mm" if xy else "XY 未读取"
        self.coordinates.setText(f"{coords}    Z {steps} · {reference}")
        if position.get("xy_motion_locked"):
            self.btn_details.setText("设备只读")
        elif position.get("xy_can_query") and not position.get("xy_ready") and not position.get("motion_busy"):
            self.btn_details.setText("核对设备")
        else:
            self.btn_details.setText("设备状态")
        self.coordinates.setToolTip("XY 为最近一次回读，Z 为指令累计\n" + self.z_reference_label.text())
        self.z_reference_label.setToolTip(self.z_reference_label.text())
        self.update_controls(position["motion_busy"])

    def on_motion_result(self, result):
        self.on_z_position(result["position"])
        request = self.pending_point
        if not request or request["request_id"] != result.get("request_id"):
            return
        self.pending_point = None
        try:
            point = cal.finish_point(request, result, self.control_thread.position_snapshot(), self.camera_diagnostic_data)
            mode = self.area_mode.currentIndex()
            if mode != request["purpose"] or self.scan_active or self.closing:
                raise ValueError("取点已取消")
            self.xy_points[mode][point["slot"]] = point
            self.show_points()
        except (ValueError, KeyError, TypeError) as error:
            self.field_message.setText("未记录：" + str(error))
        self.clear_xy_preview()

    def return_z_mark(self, mark):
        if mark in self.z_snapshot.get("marks", {}):
            self.control_thread.request_z_move(self.z_snapshot["marks"][mark],
                                               request_id=None, owner="manual")

    def on_focus_score(self, score):
        self.focus_label.setText(f"{score:.2f}")

    def on_speed(self, axis, speed):
        if self.control_thread.xy_backend == "g474" and not 0.00001 <= speed <= XY_MAX_SPEED_MM_S:
            return  # 超限的实读值单独显示，编辑框不替用户选择纠正值。
        self.speed_inputs[axis].setValue(speed)

    def on_connections(self, xy_ready, z_ready):
        self.xy_ready = xy_ready
        self.z_ready = z_ready
        self.update_controls(self.control_busy)

    def update_controls(self, busy):
        self.control_busy = busy
        manual = self.z_snapshot.get("control_owner", "manual") == "manual" and not self.scan_active
        if not busy:
            self.end_jog(stop=False)  # worker 已结案/有界停止，不因刷新按钮再发一笔 STOP。
        for button, axis in self.motion_buttons:
            ready = self.z_ready if axis == "Z" else self.xy_ready
            if axis == "Z":
                ready = ready and self.z_snapshot.get("z_motion_ready", True)
            elif ready and self.control_thread.xy_backend == "g474":
                profile = self.z_snapshot.get("xy_profile") or {}
                axes = button.property("xy_axes") or axis
                ready = all(profile.get(f"RS_{a}", 0) & 0x02 for a in axes)
            # 正在按住的按钮必须保留，以便接收 released。
            button.setEnabled(ready and manual and (not busy or button is self.jog_button))
        for amount in self.axis_inputs.values():
            amount.setEnabled(not busy and manual)
        g474 = self.control_thread.xy_backend == "g474"
        can_set = self.z_snapshot.get("xy_can_configure", False) if g474 else self.xy_ready
        can_set = can_set and not busy and manual and not self.closing
        for axis, speed in self.speed_inputs.items():
            speed.setEnabled(can_set)
            self.speed_buttons[axis].setEnabled(can_set)
        self.btn_xy_defaults.setEnabled(g474 and can_set)
        self.btn_position.setEnabled(self.z_snapshot.get("xy_can_query", self.xy_ready)
                                     and not busy and manual and not self.closing)
        z_idle = self.z_ready and not busy and manual
        self.btn_xy_check.setEnabled(not self.offline and not self.closing and not busy and manual
                                     and bool(self.control_thread.xy_port))
        valid = self.z_snapshot.get("z_position_valid", False)
        for button in self.z_reference_buttons:
            button.setEnabled(z_idle and self.z_snapshot.get("z_can_reference", valid))
        for button in self.z_mark_buttons.values():
            button.setEnabled(z_idle and valid and self.z_snapshot.get("z_reference_confirmed", False))
        for button in self.z_return_buttons.values():
            button.setEnabled(z_idle and valid and self.z_snapshot.get("allowed_z_range") is not None)
        self.btn_z_invalidate.setEnabled(z_idle and valid)
        self.update_scan_plan()

    def update_scan_plan(self):
        width = self.camera_diagnostic_data.get("width", 0)
        height = self.camera_diagnostic_data.get("height", 0)
        try:
            plan = make_scan_plan(self.scan_a.value(), self.scan_b.value(), self.scan_interval.value(), width, height, self.roi)
            if self.fine_scan_source:
                check_fine_scan({"parent_run_id": self.fine_scan_source["run_id"], "parent_selection": self.fine_scan_source,
                    "a_steps": self.scan_a.value(), "b_steps": self.scan_b.value()}, self.z_snapshot)
            self.scan_plan_label.setText(f"{plan['target_count']} 点 · {'A→B 正向' if plan['scan_direction'] > 0 else 'A→B 反向'}\n"
                f"原图未压缩约 {plan['raw_image_bytes'] / 1048576:.1f} MiB\n"
                f"磁盘保守预算 {plan['disk_estimate_bytes'] / 1048576:.1f} MiB\n"
                f"处理内存预算约 {plan['memory_estimate_bytes'] / 1048576:.1f} MiB")
            plan_ok = True
        except ValueError as error:
            self.scan_plan_label.setText(str(error) if width and height else "等待相机尺寸及有效的 A/B")
            plan_ok = False
        idle = not self.scan_active and not self.closing
        for widget in self.scan_inputs:
            widget.setEnabled(idle)
        self.btn_roi.setEnabled(idle and self.current_frame is not None)
        ready = (self.z_ready and self.exposure_connected and self.gain_connected
                 and self.z_snapshot.get("z_reference_confirmed", False)
                 and self.z_snapshot.get("z_position_valid", False)
                 and self.z_snapshot.get("allowed_z_range") is not None
                 and self.z_snapshot.get("control_owner", "manual") == "manual"
                 and not self.control_busy and not self.camera_locked)
        self.btn_scan.setEnabled(idle and ready and plan_ok)
        self.update_record_actions()
        self.update_xy_controls()

    def change_area_mode(self):
        mode = self.area_mode.currentIndex()
        if mode != 2:
            self.range_mode = mode
        self.page = "cal" if mode == 2 else "xy"
        if mode != 2:
            self.xy_stage = "area" if mode == 1 else "route"
        self.pending_point = None
        self.btn_field_box.setChecked(False)
        self.btn_roi.setChecked(False)
        if self.area_mode.currentIndex():
            self.scan_panel.btn_expand.setChecked(False)
        self.show_workspace()
        self.clear_xy_preview()
        self.update_scan_plan()

    def invalidate_points(self, reason):
        if self.pending_point or any(any(points) for points in self.xy_points.values()):
            self.pending_point = self.field_fit = None
            self.xy_points = {1: [None]*4, 2: [None]*5}
            self.show_points()
            self.field_message.setText(reason)
        self.clear_xy_preview()

    def clear_points(self):
        mode = self.area_mode.currentIndex()
        if not mode:
            return
        self.pending_point = None
        self.xy_points[mode] = [None] * len(self.xy_points[mode])
        if mode == 2:
            self.field_fit = None
        self.show_points()
        self.clear_xy_preview()

    def change_magnification(self):
        self.field_confirm.setChecked(False)
        self.invalidate_points("倍率标识已变，请重新取点")

    def clear_height(self):
        self.last_revisit = self.xy_focus_source = None
        self.xy_range_confirm.setChecked(False)
        if self.scan_status.text() == self.height_notice:
            self.scan_status.setText("原固定高度已失效，请重新确认 Z 高度")
            self.scan_status.setToolTip("")
        self.height_notice = None

    def sample_changed(self):
        self.clear_height()
        self.clear_xy_preview()
        self.update_record_actions()

    def show_points(self):
        mode = self.area_mode.currentIndex()
        points = self.xy_points.get(mode, [])
        names = ("左上", "右上", "右下", "左下", "中心") if mode == 2 else ("角 1", "角 2", "角 3", "角 4")
        for i, button in enumerate(self.point_buttons):
            button.setVisible(i < len(points) and (mode == 2 or self.xy_stage == "area"))
            if i < len(points):
                p = points[i]
                button.setText(("重录" if p else "记录") + names[i])
                button.setToolTip(f"X {p['xy_mm']['x_mm']:.4f}  Y {p['xy_mm']['y_mm']:.4f} mm" if p else "重新查询双轴坐标")
        for w in (self.btn_field_box, self.btn_field_save):
            w.setVisible(mode == 2)
        for w in (self.btn_field_load, self.btn_field_remove):
            w.setVisible(mode != 2)
        self.btn_points_clear.setVisible(mode == 2 or mode == 1 and self.xy_stage == "area")
        note = ""
        try:
            if mode == 2:
                self.field_fit = None
                note = "填写倍率，框选包围图像中心的有效区。将同一特征依次移到四角，最后对准中心。"
                if self.field_rect:
                    note += f"\n原图有效区 {self.field_rect} px"
                if all(points[:4]):
                    fit = cal.fit_field(points if points[4] else points[:4], self.field_rect, self.field_mag.text())
                    note = f"四角 RMS {fit['rms_mm']:.5f} mm，最大 {max(fit['corner_error_px']):.2f} px"
                    if fit["center_check"]:
                        note += f"\n中心偏差 {fit['center_check']['error_px']:.2f} px"
                    note += f" · 筛查线 {fit['limit_px']:.2f} px"
                    if fit["passed"]:
                        self.field_fit = fit
                        note += "\n复核通过，可保存后在采集模式载入"
                    elif max(fit["corner_error_px"]) > fit["limit_px"] or points[4]:
                        note += "\n残差超限，请核对特征并重录"
                    else:
                        note += "\n请独立记录中心点"
            if mode == 1:
                note = "如需标定步长，请先填写倍率并载入。将四个不同样品角依次移至中心准星。"
                if all(points):
                    bounds = cal.corner_bounds(points, cal.point_context(self.control_thread.position_snapshot(),
                                                                       self.camera_diagnostic_data))
                    note = (f"首点 ({bounds['x_min_mm']:.4f}, {bounds['y_min_mm']:.4f}) mm\n"
                            "四角已记录。可在矩形内调焦，或查看路线。")
            if points and not all(points):
                note += f"\n已记录 {sum(p is not None for p in points)} / {len(points)}"
        except (ValueError, KeyError, TypeError) as error:
            note = str(error)
        self.field_message.setText(note)
        self.field_message.setToolTip(note)
        self.field_message.setMinimumHeight(self.field_message.fontMetrics().lineSpacing() * (
            4 if mode == 2 else 3 if mode == 1 else 1))
        if self.current_frame is not None:
            self.on_frame(self.current_frame)

    def record_xy_point(self, slot):
        mode = self.area_mode.currentIndex()
        if (self.pending_point or self.scan_active or self.offline or self.closing or not mode
                or self.current_frame is None or self.camera_locked):
            return
        try:
            camera = self.camera_diagnostic_data
            if self.current_frame.shape[:2] != (camera.get("height"), camera.get("width")):
                raise ValueError("当前画面尺寸与相机不符")
            rect = self.field_rect if mode == 2 else None
            if mode == 2 and (not rect or not self.field_mag.text().strip()):
                raise ValueError("请填写倍率并先框选有效区")
            request = cal.begin_point(self.control_thread.position_snapshot(), camera, rect, slot)
            request["purpose"] = mode
            self.pending_point = request
            if not self.control_thread.send_command("position", request_id=request["request_id"]):
                self.pending_point = None
                raise ValueError("查询未提交，请等待当前任务结束")
            self.xy_points[mode][slot] = None
            if mode == 2:
                self.xy_points[2][4] = None
            self.show_points()
            self.field_message.setText("正在读取双轴实际位置…")
            self.clear_xy_preview()
        except (ValueError, KeyError, TypeError) as error:
            self.field_message.setText(str(error))

    def save_field(self):
        if not self.field_fit:
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存已复核的标定", "field.json", "标定文件 (*.json)")
        if path and self.field_fit:
            try:
                cal.save_field(path, self.field_fit)
                self.field_message.setText("已保存。切换到四角取区或手填范围后载入并确认。")
            except (OSError, ValueError) as error:
                self.field_message.setText(str(error))

    def load_field(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择视野标定", "", "标定文件 (*.json)")
        if not path:
            return
        self.field_confirm.setChecked(False)
        try:
            self.field_profile = cal.load_field(path, self.camera_diagnostic_data, self.field_mag.text())
            self.field_message.setText("已载入，请核对实际光路并勾选确认")
        except (OSError, ValueError) as error:
            self.field_profile = None
            self.field_message.setText("未载入，请先填当前倍率并核对模式：" + str(error))
        self.clear_xy_preview()

    def remove_field(self):
        self.field_profile = None
        self.field_confirm.setChecked(False)
        self.show_points()
        self.clear_xy_preview()

    def clear_xy_preview(self, *args):
        self.xy_preview_plan = None
        self.disk_ok = False
        self.first_confirm.setChecked(False)
        self.xy_range_confirm.setChecked(False)
        self.disk_label.clear()
        self.route_estimate.clear()
        if self.xy_route_dialog is not None:
            self.xy_route_dialog.hide()
        if self.page == "xy" and self.xy_stage == "route" and not self.scan_active:
            self.show_xy_result = False
            self.estimate_timer.start()
        self.update_xy_controls()

    def toggle_xy_results(self):
        if self.show_xy_result:
            self.preview_xy_route()
            return
        self.show_xy_result = True
        self.first_confirm.setChecked(False)
        self.xy_range_confirm.setChecked(False)
        self.show_workspace()
        self.update_xy_controls()

    def refresh_disk(self):
        if self.scan_active or self.closing or not self.xy_preview_plan:
            return
        try:
            missing, text = disk_budget(self.scan_output.text(), self.xy_preview_plan["disk_estimate_bytes"])
            self.disk_ok = missing == 0
        except (OSError, ValueError, RuntimeError) as error:
            self.disk_ok = False
            text = "无法核实磁盘空间：" + str(error)
        self.disk_label.setText(text)
        self.disk_label.setToolTip(self.scan_output.text() + "\n" + text)
        self.disk_label.setStyleSheet("color:#246057;" if self.disk_ok else "color:#ac3330;font-weight:bold;")
        self.update_xy_controls()

    def estimate_xy(self):
        if (self.page == "xy" and self.xy_stage == "route" and not self.show_xy_result
                and not self.scan_active and not self.closing):
            self.preview_xy_route()


    def xy_plan_from_inputs(self):
        if self.area_mode.currentIndex() == 2:
            raise ValueError("请先结束视野标定并选择采集范围")
        config = {k: box.value() for k, box in self.xy_scan_boxes.items()}
        config.update(width=self.camera_diagnostic_data.get("width", 0), height=self.camera_diagnostic_data.get("height", 0),
            roi=self.roi, mode=self.camera_thread.mode, settle_ms=self.xy_settle.value(),
            exposure_us=round(self.exposure_box.value()*1000), field_calibration=self.field_profile,
            optical_magnification=self.field_mag.text(), field_confirmed=self.field_confirm.isChecked(),
            overlap_target=self.overlap.value()/100 if self.field_profile else .5,
            xy_corners=self.xy_points[1] if self.area_mode.currentIndex() == 1 else None)
        return make_xy_job(config, self.control_thread.position_snapshot(), self.camera_diagnostic_data)

    def update_xy_controls(self, *args):
        idle = not self.scan_active and not self.closing and not self.offline
        self.btn_history.setEnabled(not self.scan_active and not self.closing and not self.pending_point)
        mode = self.area_mode.currentIndex()
        self.field_group.setEnabled(idle and not self.pending_point)
        self.btn_field_save.setEnabled(bool(self.field_fit))
        self.btn_field_box.setEnabled(self.current_frame is not None)
        for i, button in enumerate(self.point_buttons):
            button.setEnabled(not self.control_busy and self.current_frame is not None and not self.camera_locked
                              and not self.btn_field_box.isChecked() and (i != 4 or all(self.xy_points[2][:4])))
        for widget in (self.field_confirm, self.overlap, self.overlap_slider, self.field_info):
            widget.setVisible(mode != 2 and self.field_profile is not None)
        self.btn_field_remove.setEnabled(self.field_profile is not None)
        self.btn_footprint.setVisible(self.page == "xy" and self.field_profile is not None)
        self.btn_footprint.setEnabled(bool(self.field_profile and self.field_confirm.isChecked()))
        if not self.btn_footprint.isEnabled():
            self.btn_footprint.setChecked(False)
        if self.field_profile:
            f = self.field_profile
            m = f["image_mode"]
            text = f"{m['camera_model']} · {m['width']}×{m['height']} · {f['magnification']}\n有效区 {f['rect_px']} px"
            text += f"\n中心偏差 {f['center_check']['error_px']:.2f} px · 模式 {m['mode']}"
            self.field_info.setToolTip(f"设备 {m['camera_id']} / {m['pixel_format']}\n"
                                       f"特征像素位移到台轴 mm 的矩阵 {f['pixel_to_stage']}")
            try:
                cal.check_field(f, self.camera_diagnostic_data, self.field_mag.text())
                geom = cal.field_geometry(f, self.overlap.value()/100)
                x, y = geom["step_mm"]
                text += f"\n步长 X {x:.4f} / Y {y:.4f} mm"
            except ValueError as error:
                text += "\n" + str(error)
                self.btn_footprint.setEnabled(False)
                self.btn_footprint.setChecked(False)
            self.field_info.setText(text)
        for button in (*self.pages.values(), self.btn_corners, self.btn_route, self.btn_to_z, self.btn_range_mode):
            button.setEnabled(idle and not self.pending_point)
        idle = idle and mode != 2 and not self.pending_point
        for key, box in self.xy_scan_boxes.items():
            derived = (key.endswith(("_min_mm", "_max_mm")) and mode == 1
                       or "step" in key and self.field_profile is not None)
            box.setEnabled(idle and not derived)
            box.setVisible(not derived)
            self.xy_input_labels[key].setVisible(not derived)
        self.xy_settle.setEnabled(idle)
        if mode == 2 or self.pending_point:
            self.btn_scan.setEnabled(False)
        position = self.control_thread.position_snapshot()
        free = (idle and not self.control_busy and not self.camera_locked and not position.get("motion_busy")
                and position.get("control_owner") == "manual")
        route = self.page == "xy" and self.xy_stage == "route"
        self.btn_xy_preview.setEnabled(idle and bool(self.camera_diagnostic_data.get("width")))
        self.btn_xy_results.setVisible(route and isinstance(self.scan_panel.curve, XYRouteView))
        self.btn_xy_results.setEnabled(idle)
        self.btn_xy_results.setText("返回路线" if self.show_xy_result else "采集结果")
        plan = self.xy_preview_plan
        if plan and not self.scan_active:
            if (plan["xy_start_context"] != [position.get(k) for k in (*XY_CONTEXT, "view_context_id")]
                    or plan["xy_start_mm"] != position.get("xy_position_mm")
                    or plan["xy_start_speed"] != position.get("xy_speed_mm_s")):
                self.clear_xy_preview()
                return
        active = self.scan_panel.runs.get(self.scan_panel.active_run_id)
        z_selected = bool(active and active["run"].get("scan_kind", "z") == "z")
        self.btn_xy_best.setEnabled(idle and z_selected)
        can_z = free and self.z_ready and position.get("z_motion_ready", False)
        self.z_input.setEnabled(idle)
        try:
            make_xy_focus(position, self.sample_name.text().strip())
            self.btn_current_z.setEnabled(can_z)
        except (ValueError, TypeError, KeyError):
            self.btn_current_z.setEnabled(False)
        try:
            check_z_target(position, self.input_target())
            self.btn_input_z.setEnabled(can_z)
            self.btn_input_z.setToolTip("只移动 Z，停稳后核对实时画面")
        except ValueError as error:
            self.btn_input_z.setEnabled(False)
            self.btn_input_z.setToolTip(str(error))

        pending = self.last_revisit
        selected = bool(pending and pending.get("kind") == "scan"
                        and self.scan_panel.active_run_id == pending["run_id"]
                        and self.scan_panel.selected_sample_id == pending["sample_id"])
        accept = can_z and self.exposure_connected and self.current_frame is not None and not self.monitor.isHidden()
        self.btn_xy_focus.setEnabled(accept and selected)
        self.btn_accept_z.setVisible(bool(pending and not pending.get("confirmed")))
        self.btn_accept_z.setEnabled(accept and bool(pending))
        source = self.xy_focus_source
        ready = False
        try:
            check_xy_focus(source, position, self.sample_name.text().strip())
            ready = True
            note = "已确认 " + self.describe_height(source, position)
        except (ValueError, TypeError, KeyError) as error:
            note = str(error)
        if pending and not pending.get("confirmed"):
            note = "待核对画面 · " + self.describe_height(pending, position)
        elif self.z_input.text().strip() and not self.btn_input_z.isEnabled() and free:
            note += "\n" + self.btn_input_z.toolTip()
        self.xy_focus_label.setText(note)
        self.xy_focus_label.setToolTip(note + "\n" + (pending or source or {}).get("run_id", ""))

        available = bool(route and free and plan and not self.show_xy_result and not self.btn_picture.isChecked())
        first_ok = scan_ok = False
        path = ""
        if available:
            try:
                check_xy_plan_position(plan, position, position.get("xy_connection_id"), segmented=True)
                first_ok = bool(plan["first_segments"])
                check_xy_plan_position(plan, position, position["xy_connection_id"])
                scan_ok = True
                path = "首点在单段范围内，可随采集前往" if first_ok else "当前已在首点"
            except (ValueError, TypeError, KeyError) as error:
                path = str(error)
        elif self.scan_active and self.scan_thread.task_kind == "xy_first":
            path = "正在前往首点，不拍照"
        elif route and self.btn_picture.isChecked():
            path = "请恢复布局后确认路径"
        self.path_label.setText(path)
        self.first_confirm.setVisible(route and first_ok)
        self.btn_xy_first.setVisible(route and first_ok)
        self.first_confirm.setEnabled(first_ok)
        self.btn_xy_first.setEnabled(first_ok and self.first_confirm.isChecked())
        self.xy_range_confirm.setEnabled(scan_ok)
        self.btn_xy_scan.setEnabled(scan_ok and ready and self.disk_ok and self.xy_range_confirm.isChecked()
                                    and self.exposure_connected and self.gain_connected)

    def describe_height(self, source, position):
        kind = source["kind"]
        title = {"input": "输入", "current": "当前位置", "scan": "扫描"}[kind]
        if kind == "scan":
            title = f"{source['run_id'][:7]} · 第 {source['sample_id']+1} 点"
        if source.get("source_view_id", source["context"]["view_context_id"]) != position.get("view_context_id"):
            title += " · 视野已变"
        return f"Z {source['target_steps']:+d} · {title}"

    def input_target(self):
        text = self.z_input.text().strip().replace("−", "-")
        digits = text[1:] if text[:1] in ("+", "-") else text
        if not digits.isascii() or not digits.isdecimal():
            raise ValueError("请输入有符号整数脉冲，如 -197")
        return int(text)

    def select_best_z(self):
        try:
            panel = self.scan_panel
            entry = panel.runs[panel.active_run_id]
            record = best_focus_point(entry["run"], entry["records"].values())
            panel.select_point(record["sample_id"])
            self.scan_status.setText(f"已选择本轮最高分点：Z {record['target_steps']:+d}；点击“移动到此高度”才移动")
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText("最高分点未选择：" + str(error))

    def use_current_z(self):
        if self.offline or self.closing or self.scan_active or self.pending_point or self.control_busy or self.camera_locked:
            return
        try:
            _, position = self.record_action_context(height_only=True)
            source = make_xy_focus(position, self.sample_name.text().strip())
            self.xy_focus_source = source
            self.last_revisit = None
            self.xy_range_confirm.setChecked(False)
            self.height_notice = f"使用当前 Z {source['target_steps']:+d} 脉冲，未发送运动"
            self.scan_status.setText(self.height_notice)
            self.scan_status.setToolTip(self.height_notice)
        except (ValueError, TypeError, KeyError) as error:
            self.scan_status.setText("未采用当前 Z：" + str(error))
        self.update_xy_controls()

    def confirm_fixed_z(self):
        try:
            position = self.control_thread.position_snapshot()
            if (self.offline or self.closing or self.scan_active or self.control_busy or self.pending_point
                    or self.camera_locked or position["motion_busy"] or position["control_owner"] != "manual"):
                raise ValueError("请在设备连接且空闲时确认")
            source = self.last_revisit
            if not source:
                raise ValueError("请先显式返回所选高度，再核对实时画面")
            if self.page == "z" and (source.get("run_id") != self.scan_panel.active_run_id
                                    or source.get("sample_id") != self.scan_panel.selected_sample_id):
                raise ValueError("选点已改变，请核对定位目标")
            check_xy_focus(source, position, self.sample_name.text().strip(), pending=True)
            if not self.exposure_connected or self.current_frame is None or self.monitor.isHidden():
                raise ValueError("请先查看相机实时画面")
            source["confirmed"] = True
            self.xy_focus_source = copy.deepcopy(source)
            self.xy_range_confirm.setChecked(False)
            if self.page == "z" and self.from_xy:
                self.switch_page("xy", "route" if not self.area_mode.currentIndex() or all(self.xy_points[1]) else "area")
            self.height_notice = "已确认 " + self.describe_height(source, position) + "，采集中不发送 Z 运动"
            self.scan_status.setText(self.height_notice)
            self.scan_status.setToolTip(self.height_notice)
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText("固定 Z 未确认：" + str(error))
        self.update_xy_controls()

    def preview_xy_route(self):
        if self.scan_active or self.closing or self.offline:
            return
        if self.page != "xy" or self.xy_stage != "route":
            self.switch_page("xy", "route")
        self.estimate_timer.stop()
        self.show_xy_result = False
        try:
            plan = self.xy_plan_from_inputs()
        except (ValueError, KeyError, TypeError) as error:
            self.clear_xy_preview()
            self.estimate_timer.stop()
            self.route_estimate.setText("XY 路线无效：" + str(error))
            self.path_label.setText(str(error))
            return
        duration = f"约 {plan['estimate']['seconds']:.1f} 秒" if plan["estimate"] else "暂无法估时"
        self.route_estimate.setText(f"{plan['rows']} 行 × {plan['columns']} 列 · {plan['target_count']} 张 · {duration}")
        if same_xy_route(plan, self.xy_preview_plan):
            self.xy_preview_plan["estimate"] = plan["estimate"]
            self.time_label.setText(duration)
            if self.xy_route_dialog.isHidden() and not self.btn_picture.isChecked():
                self.show_workspace()
            self.refresh_disk()
            return
        self.xy_preview_plan = plan
        self.first_confirm.setChecked(False)
        self.xy_range_confirm.setChecked(False)
        if self.xy_route_dialog is not None:
            self.xy_route_dialog.setParent(None)
            self.xy_route_dialog.deleteLater()
        dialog = QWidget()
        layout = QHBoxLayout(dialog)
        steps = plan["planned_steps_mm"]
        end = " / ".join(f"{steps[a][-1]:.4f}" if steps[a] else "无" for a in "xy")
        start = plan["xy_start_mm"]
        first = plan["targets"][0]
        origin = f"({start['x_mm']:.4f}, {start['y_mm']:.4f})" if start else "未回读"
        coverage = "手填步长，未按标定估算重叠"
        if plan["field_geometry"]:
            w, h = plan["field_of_view_mm"]
            ratios = plan["planned_overlap"]
            actual = " / ".join(f"{min(ratios[a]):.1%}" if ratios[a] else "无" for a in "xy")
            coverage = (f"内接台轴画幅 {w:.4f} × {h:.4f} mm，目标重叠 {plan['overlap_target']:.2%}，"
                        f"规划最小面积重叠 X / Y {actual}（未配准）")
        self.time_label = QLabel(duration)
        self.time_label.setToolTip("按轴速、停稳、曝光等待及三帧估算，未计加减速、通信和写盘。缺少速度、起点或曝光时不估时。")
        segments = plan["first_segments"]
        summary = QLabel(f"{plan['rows']} 行 × {plan['columns']} 列，共 {plan['target_count']} 张\n"
            f"X {plan['x_min_mm']:.4f}…{plan['x_max_mm']:.4f} mm，步长 {plan['x_step_mm']:.4f} mm\n"
            f"Y {plan['y_min_mm']:.4f}…{plan['y_max_mm']:.4f} mm，步长 {plan['y_step_mm']:.4f} mm\n"
            f"末段 X / Y {end} mm。{coverage}\n"
            f"首点路径 {origin} → ({first['x_mm']:.4f}, {first['y_mm']:.4f}) mm\n"
            "请确认路径和整个外接矩形均无障碍，可能包含样品外区域。连线仅为示意。")
        summary.setWordWrap(True)
        summary.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        route = XYRouteView()
        route.setMinimumHeight(210)
        route.setMaximumHeight(900)
        route.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        route.setToolTip("平面投影示意，首段按起点和目标连线表示。请核实整个矩形及到首点的路径。")
        route.targets = copy.deepcopy(plan["targets"])
        route.preview = plan
        route.caption = f"蛇形路线  ·  橙色为首点路径（{len(segments)} 段）" + ("  ·  蓝框为首点画幅" if plan["field_geometry"] else "")
        detail = QLabel("点击路线点查看目标 · 不移动平台")
        detail.setStyleSheet("color:#006a60; font-weight:bold;")
        detail.setWordWrap(True)
        def show_target(index):
            target = plan["targets"][index]
            detail.setText(f"第 {index+1} 张 · {target['row']+1} 行 {target['column']+1} 列　"
                           f"({target['x_mm']:.4f}, {target['y_mm']:.4f}) mm")
        route.target_selected.connect(show_target)
        layout.addWidget(route, 5)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        notes = QWidget()
        info = QVBoxLayout(notes)
        info.setContentsMargins(5, 0, 5, 0)
        info.addWidget(detail)
        info.addWidget(self.time_label)
        info.addWidget(summary)
        if segments:
            coords = QComboBox()
            coords.addItems([f"第 {i}/{len(segments)} 段 → ({p['x_mm']:.4f}, {p['y_mm']:.4f}) mm"
                             for i, p in enumerate(segments, 1)])
            coords.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            coords.setToolTip("查看各段终点，选择不移动；每段每轴最多 10 mm")
            info.insertWidget(2, coords)
        info.addStretch()
        scroll.setWidget(notes)
        layout.addWidget(scroll, 6)
        self.xy_route_dialog = dialog
        self.image_splitter.addWidget(dialog)
        self.scan_panel.btn_expand.setChecked(False)
        self.show_workspace()
        self.image_splitter.setSizes([390, 0, 290])
        self.refresh_disk()

    def start_xy_first(self):
        self.start_xy_scan(first_only=True)

    def start_xy_scan(self, *, first_only=False):
        if self.scan_active or self.closing or self.offline or self.pending_point:
            return
        title = "前往首点" if first_only else "XY 采集"
        try:
            plan = self.xy_plan_from_inputs()
            confirm = self.first_confirm if first_only else self.xy_range_confirm
            if (self.page != "xy" or self.xy_stage != "route" or self.show_xy_result or self.btn_picture.isChecked()
                    or not same_xy_route(plan, self.xy_preview_plan) or not confirm.isChecked()):
                raise ValueError("请核对最新路线并确认区域、路径和位置容差")
            position = self.control_thread.position_snapshot()
            if position["motion_busy"] or position["control_owner"] != "manual" or self.camera_locked:
                raise ValueError("当前设备忙，未发送运动")
            check_xy_plan_position(plan, position, position["xy_connection_id"], segmented=first_only)
            if first_only:
                if not plan["first_segments"]:
                    raise ValueError("当前已经在首点")
            else:
                check_xy_focus(self.xy_focus_source, position, self.sample_name.text().strip())
                self.refresh_disk()
                if not self.disk_ok:
                    raise ValueError(self.disk_label.text())
            config = {key: box.value() for key, box in self.xy_scan_boxes.items()}
            config.update(plan, field_confirmed=self.field_confirm.isChecked(),
                          xy_camera=copy.deepcopy(self.camera_diagnostic_data))
            config.update(position=position, focus_source=copy.deepcopy(self.xy_focus_source),
                range_confirmed=not first_only, first_confirmed=first_only,
                settle_ms=self.xy_settle.value(), width=self.camera_diagnostic_data.get("width", 0),
                height=self.camera_diagnostic_data.get("height", 0), roi=copy.deepcopy(self.roi),
                mode=self.camera_thread.mode, sample_name=self.sample_name.text().strip(),
                output_dir=self.scan_output.text().strip(), exposure_us=round(self.exposure_box.value() * 1000),
                gain_percent=self.gain_box.value())
            if not self.scan_thread.configure(config, "xy_first" if first_only else "xy_scan"):
                raise ValueError("上一次任务尚未收尾")
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText(title + "未开始：" + str(error))
            return
        self.clear_xy_preview()
        self.btn_roi.setChecked(False)
        self.scan_active = True
        self.on_capture_lock(self.camera_locked)
        self.update_controls(self.control_busy)
        self.scan_status.setText(title + "：正在预检，尚未移动")
        self.scan_thread.start()

    def record_action_context(self, height_only=False):
        if self.offline or self.closing:
            raise ValueError("离线浏览或正在关闭，不能定位")
        if self.scan_active or self.control_busy or self.camera_locked or self.pending_point:
            raise ValueError("当前任务尚未结束")
        position = self.control_thread.position_snapshot()
        if (not self.z_ready or position.get("motion_busy") or not position.get("z_motion_ready")
                or position.get("control_owner") != "manual"):
            raise ValueError("Z 未连接或控制权正由其他任务持有")
        if any(position.get(k) != self.z_snapshot.get(k) for k in
               ("view_context_id", "connection_id", "z_reference_id", "z_command_steps", "z_motion_index", "allowed_z_range")):
            raise ValueError("当前位置、视野或参考已改变，请等待界面更新后重新核对")
        if height_only:
            return None, position
        entry = self.scan_panel.runs.get(self.scan_panel.active_run_id)
        if entry is None:
            raise ValueError("请先选择扫描曲线")
        if entry["run"].get("scan_kind", "z") != "z":
            raise ValueError("XY 图块只供查看和导出；Z 回位请选择 Z 扫描曲线")
        check_z_target(position, reference=dict(entry["run"], view_context_id=position["view_context_id"]))
        return entry, position

    def update_record_actions(self):
        panel = self.scan_panel
        panel.btn_revisit.setEnabled(False)
        panel.btn_fine_scan.setEnabled(False)
        try:
            entry, position = self.record_action_context()
        except (ValueError, KeyError, TypeError) as error:
            panel.action_hint.setText(str(error))
            panel.action_hint.setToolTip(str(error))
            panel.btn_revisit.setToolTip(str(error))
            panel.btn_fine_scan.setToolTip(str(error))
            return
        try:
            record = panel.records.get(panel.selected_sample_id)
            if record is None:
                raise ValueError("请先点选一个已保存的采样点")
            target = height_target(entry["run"], record, position, self.sample_name.text().strip())
            panel.btn_revisit.setEnabled(True)
            changed = entry["run"].get("view_context_id") != position.get("view_context_id")
            hint = ("视野已变 · " if changed else "") + f"当前 {position['z_command_steps']:+d} → 目标 {target:+d} 脉冲 · 只动 Z"
            panel.btn_revisit.setToolTip(f"{entry['run']['run_id']}\n{hint}；未补偿反向间隙")
        except (ValueError, KeyError, TypeError) as error:
            hint = str(error)
            panel.btn_revisit.setToolTip(hint)
        panel.action_hint.setText(hint)
        panel.action_hint.setToolTip(hint)
        try:
            source = make_fine_source(entry["run"], panel.selected_records(), panel.selected_interval)
            if (entry["run"].get("width"), entry["run"].get("height")) != (
                    self.camera_diagnostic_data.get("width", 0), self.camera_diagnostic_data.get("height", 0)):
                raise ValueError("当前相机尺寸与原扫描不一致")
            check_fine_scan({"parent_run_id": source["run_id"], "parent_selection": source,
                "a_steps": source["targets"][0], "b_steps": source["targets"][-1]}, position)
            panel.btn_fine_scan.setEnabled(True)
            panel.btn_fine_scan.setToolTip(f"沿原方向填入 A {source['targets'][0]:+d}、B {source['targets'][-1]:+d}；点击开始后才运动")
        except (ValueError, KeyError, TypeError) as error:
            panel.btn_fine_scan.setToolTip(str(error))

    def return_selected_point(self, *, entered=False):
        try:
            entry, position = self.record_action_context(height_only=entered)
            sample = self.sample_name.text().strip()
            config = {"position": position, "sample_name": sample,
                      "settle_ms": self.scan_settle.value(), "approach_steps": 0}
            if entered:
                target = self.input_target()
                check_z_target(position, target)
                config.update(height_kind="input", target_steps=target)
            else:
                record = self.scan_panel.records.get(self.scan_panel.selected_sample_id)
                if record is None:
                    raise ValueError("请先选中一个采样点")
                target = height_target(entry["run"], record, position, sample)
                config.update(height_kind="scan", source_run=entry["run"], record=record)
            if not self.scan_thread.configure(config, kind="revisit"):
                raise ValueError("上一次任务尚未收尾")
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText("回位未开始：" + str(error))
            self.update_record_actions()
            return
        self.btn_roi.setChecked(False)
        self.scan_panel.btn_expand.setChecked(False)
        self.xy_range_confirm.setChecked(False)
        self.scan_active = True
        self.on_capture_lock(self.camera_locked)
        self.update_controls(self.control_busy)
        self.scan_status.setText(f"回位：正在预检，目标 {target:+d} 脉冲")
        self.scan_thread.start()

    def prepare_fine_scan(self):
        try:
            entry, position = self.record_action_context()
            run = entry["run"]
            source = make_fine_source(run, self.scan_panel.selected_records(), self.scan_panel.selected_interval)
            a, b = source["targets"][0], source["targets"][-1]
            check_fine_scan({"parent_run_id": source["run_id"], "parent_selection": source,
                             "a_steps": a, "b_steps": b}, position)
            width, height = self.camera_diagnostic_data.get("width", 0), self.camera_diagnostic_data.get("height", 0)
            if (run.get("width"), run.get("height")) != (width, height):
                raise ValueError("当前相机尺寸与原扫描不一致，请恢复原模式后再建立精扫")
            make_scan_plan(a, b, self.scan_interval.value(), width, height, run.get("roi"))
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText("精扫未准备：" + str(error))
            return
        self.fine_scan_source = copy.deepcopy(source)
        self.scan_a.setValue(a)
        self.scan_b.setValue(b)
        self.roi = copy.deepcopy(run.get("roi"))
        self.roi_label.setText("ROI：" + (", ".join(map(str, self.roi)) if self.roi is not None else "全图"))
        self.clear_xy_preview()
        self.refresh_roi()
        self.sample_name.setText(str(run.get("sample_name") or ""))
        self.fine_source_label.setText("精扫来源：" + source["run_id"])
        self.fine_source_label.setToolTip(f"{source['run_id']}\nA {a:+d} → B {b:+d} 脉冲；参考和视野保持一致")
        self.fine_source_widget.show()
        self.control_scroll.ensureWidgetVisible(self.scan_a)
        self.btn_roi.setChecked(False)
        self.update_scan_plan()
        self.scan_status.setText(f"精扫已准备：A {a:+d} → B {b:+d} 脉冲；调整曝光和间隔后点击开始")

    def clear_fine_source(self):
        if not self.scan_active and not self.closing:
            self.fine_scan_source = None
            self.fine_source_widget.hide()
            self.update_scan_plan()

    def choose_scan_output(self):
        path = QFileDialog.getExistingDirectory(self, "选择扫描输出目录", self.scan_output.text())
        if path:
            self.scan_output.setText(path)

    def open_history(self):
        if not self.closing and not self.scan_active and self.scan_panel.choose_history(str(SAVE_DIR)):
            self.switch_page("z")
            self.scan_panel.btn_gallery.setChecked(True)
            self.scan_panel.show()
            self.image_splitter.setSizes([260, 400])
            if self.height() < 740:
                self.scan_panel.btn_expand.setChecked(True)

    def on_roi_mode(self, checked):
        if checked:
            self.roi_menu.setChecked(True)
            self.btn_field_box.setChecked(False)
            self.scan_panel.btn_expand.setChecked(False)
        else:
            self.roi_start = None
            self.roi_band.hide()

    def on_field_box(self, checked):
        if checked:
            self.btn_roi.setChecked(False)
            self.scan_panel.btn_expand.setChecked(False)
        else:
            self.roi_start = None
            self.roi_band.hide()
        self.update_xy_controls()

    def use_full_roi(self):
        if self.scan_active:
            return
        self.roi = None
        self.clear_xy_preview()
        self.btn_roi.setChecked(False)
        self.roi_label.setText("ROI：全图")
        self.refresh_roi()
        self.update_scan_plan()

    def start_scan(self):
        if self.scan_active or self.closing or self.pending_point or self.area_mode.currentIndex() == 2:
            return
        if not self.scan_output.text().strip():
            self.scan_status.setText("请先选择输出目录")
            return
        exposure_us = round(self.exposure_box.value() * 1000)
        config = {"a_steps": self.scan_a.value(), "b_steps": self.scan_b.value(),
            "interval_steps": self.scan_interval.value(), "settle_ms": self.scan_settle.value(),
            "sample_name": self.sample_name.text().strip(), "output_dir": self.scan_output.text().strip(),
            "position": copy.deepcopy(self.z_snapshot), "roi": copy.deepcopy(self.roi),
            "width": self.camera_diagnostic_data.get("width", 0), "height": self.camera_diagnostic_data.get("height", 0),
            "mode": self.camera_thread.mode, "exposure_us": exposure_us,
            "gain_percent": self.gain_box.value()}
        if self.fine_scan_source:
            config.update(parent_run_id=self.fine_scan_source["run_id"], parent_selection=copy.deepcopy(self.fine_scan_source))
        try:
            make_scan_plan(config["a_steps"], config["b_steps"], config["interval_steps"], config["width"], config["height"], config["roi"])
            check_fine_scan(config, self.control_thread.position_snapshot())
        except ValueError as error:
            self.scan_status.setText(f"扫描计划无效：{error}")
            return
        if not self.scan_thread.configure(config):
            self.scan_status.setText("上一次扫描尚未收尾")
            return
        self.btn_roi.setChecked(False)
        self.scan_active = True
        self.on_capture_lock(self.camera_locked)
        self.update_controls(self.control_busy)
        self.scan_status.setText("扫描：正在预检，尚未移动")
        self.scan_thread.start()

    def on_scan_state(self, state):
        names = {"PREPARING": "预检", "MOVING": "移动", "SETTLING": "停稳等待",
                 "CAPTURING": "采集三帧", "PROCESSING": "评分选图", "SAVING": "保存本点",
                 "COMPLETED": "完成", "CANCELLED": "已取消", "FAILED": "失败"}
        title = {"revisit": "回位：", "xy_first": "前往首点：", "xy_scan": "XY 采集："}.get(self.scan_thread.task_kind, "扫描：")
        self.scan_status.setText(title + names.get(state, state))

    def on_scan_prepared(self, payload):
        self.scan_panel.begin_run(payload)
        self.page = "xy" if payload["run"].get("scan_kind") == "xy" else "z"
        if self.page == "xy":
            self.xy_stage = "route"
            self.show_xy_result = True
        self.btn_picture.setChecked(False)
        self.show_workspace()
        self.image_splitter.setSizes([390, 310, 0])
        if self.height() < 740:
            self.scan_panel.btn_expand.setChecked(True)

    def on_scan_result(self, result):
        if result.get("kind") == "xy_first":
            name = {"completed": "已到达首点", "cancelled": "前往首点已取消", "failed": "前往首点失败"}[result["status"]]
            finished = sum(s["status"] == "completed" for s in result["segments"])
            self.scan_status.setText(f"{name} · 已核验 {finished} 段 · " +
                (result.get("cleanup_error") or result.get("error") or "未拍照，请另行确认采集路线"))
            self.scan_status.setToolTip(str(result["segments"]) + "\n" + str(result.get("motion_failure") or ""))
            return
        if result.get("kind") == "revisit":
            if result["status"] == "completed":
                self.last_revisit = result.get("focus_candidate")
                if self.last_revisit:
                    self.xy_focus_source = None
            name = {"completed": "完成", "cancelled": "已取消", "failed": "失败"}[result["status"]]
            target = result.get("target_steps")
            target_text = f"{target:+d}" if type(target) is int else "未确认"
            preview_note = ("请对照实时预览" if self.exposure_connected else "相机未连接，当前没有新的实时画面")
            self.scan_status.setText(f"回位{name}，目标 {target_text} 脉冲\n" +
                (result.get("cleanup_error") or result.get("error") or f"指令位置已确认；{preview_note}，未补偿反向间隙"))
            self.scan_status.setToolTip(str(result.get("source_run_id")))
            return
        if result.get("run_id"):
            self.scan_panel.finish_run(result)
        name = {"completed": "完成", "cancelled": "已取消", "failed": "失败"}[result["status"]]
        title = "XY 采集" if result.get("scan_kind") == "xy" else "扫描"
        self.scan_status.setText(f"{title}{name}，已保存 {result['committed_count']} 点\n"
            + (result.get("cleanup_error") or result.get("error") or "结束后停留在终点，未自动回位"))
        self.scan_status.setToolTip(result.get("run_dir") or "未创建 Run")

    def on_scan_stopped(self):
        self.scan_active = False
        self.on_z_position(self.control_thread.position_snapshot())
        self.on_capture_lock(self.camera_locked)
        if self.page == "xy" and self.xy_stage == "route":
            self.show_workspace()
            self.estimate_timer.start()

    def start_jog(self, axis, direction, button):
        # 鼠标移出再移入也可能触发 pressed；必须真正重新按下才能再次运动。
        if self.jog_needs_press:
            button.setDown(False)
            return
        self.jog_needs_press = True
        self.jog_button = button
        if self.control_thread.send_command("jog", axis, direction):
            self.jog_timer.start()
        else:
            self.jog_button = None

    def keep_jog(self):
        if self.jog_button is not None and self.jog_button.isDown() and self.isActiveWindow():
            self.control_thread.jog_alive = time.monotonic()
        else:
            self.end_jog()

    def end_jog(self, stop=True):
        self.jog_timer.stop()
        if self.jog_button is not None:
            button = self.jog_button
            self.jog_button = None
            if stop:
                self.control_thread.stop_motion()
            button.setDown(False)

    def stop_movement(self):
        if self.pending_point:
            self.pending_point = None
            self.field_message.setText("取点已取消")
            self.update_xy_controls()
        if self.scan_active:
            self.scan_thread.cancel_task()
            task = {"revisit": "Z 回位", "xy_first": "前往首点"}.get(self.scan_thread.task_kind, "扫描")
            self.scan_status.setText(task + "：正在停止，等待当前动作收尾")
        self.end_jog(stop=False)
        self.control_thread.stop_motion()
        self.camera_thread.cancel_capture()
        self.on_text("已请求全局停止，等待控制器确认" if self.control_thread.z_backend == "g474"
                     else "已请求停止；Z 将走完当前短段后停止")

    def eventFilter(self, watched, event):
        if watched is self.saved_crop and event.type() == QEvent.Resize:
            self.update_comparison()
        if watched is self.video_label and event.type() == QEvent.Resize and self.current_frame is not None:
            self.roi_start = None
            self.roi_band.hide()
            self.on_frame(self.current_frame)
        if (watched is self.video_label and (self.btn_roi.isChecked() or self.btn_field_box.isChecked())
                and not self.scan_active and self.current_frame is not None):
            if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
                self.roi_start = event.pos()
                self.roi_band.setGeometry(QRect(self.roi_start, self.roi_start))
                self.roi_band.show()
                return True
            if event.type() == QEvent.MouseMove and self.roi_start is not None:
                self.roi_band.setGeometry(QRect(self.roi_start, event.pos()).normalized())
                return True
            if event.type() == QEvent.MouseButtonRelease and self.roi_start is not None:
                start = self.roi_start
                try:
                    rect = roi_from_drag((start.x(), start.y()), (event.x(), event.y()),
                        (self.video_label.width(), self.video_label.height()),
                        (self.current_frame.shape[1], self.current_frame.shape[0]),
                        (self.video_label.pixmap().width(), self.video_label.pixmap().height()))
                    if self.btn_field_box.isChecked():
                        x, y, rw, rh = rect
                        height, width = self.current_frame.shape[:2]
                        cx, cy = (width-1)/2, (height-1)/2
                        if not x < cx < x+rw-1 or not y < cy < y+rh-1:
                            raise ValueError("有效区须包围画面中心，请重新框选")
                        self.field_rect = rect
                        self.clear_points()
                    else:
                        self.roi = rect
                        self.show_roi.setChecked(True)
                        self.roi_label.setText("ROI：" + ", ".join(map(str, self.roi)) + "（原图像素）")
                        self.clear_xy_preview()
                except ValueError as error:
                    (self.field_message if self.btn_field_box.isChecked() else self.roi_label).setText(str(error))
                self.btn_roi.setChecked(False)
                self.btn_field_box.setChecked(False)
                self.refresh_roi()
                self.update_scan_plan()
                return True
        if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
            self.jog_needs_press = False
        if event.type() == QEvent.KeyPress and event.key() == Qt.Key_Space and not event.isAutoRepeat():
            self.jog_needs_press = False
        if event.type() == QEvent.KeyPress and event.key() == Qt.Key_Escape:
            self.btn_roi.setChecked(False)
            self.btn_field_box.setChecked(False)
            self.stop_movement()
            return True
        if self.jog_button is not None:
            if (event.type() == QEvent.ApplicationDeactivate
                    or (watched is self and event.type() == QEvent.WindowDeactivate)
                    or (watched is self.jog_button and event.type() == QEvent.Leave)
                    or event.type() == QEvent.MouseButtonRelease):
                self.end_jog()
        return super().eventFilter(watched, event)

    def on_frame(self, frame):
        first = self.current_frame is None
        self.current_frame = frame
        rgb = cv.cvtColor(frame, cv.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        image = QImage(rgb.data, w, h, w * ch, QImage.Format_RGB888).copy()
        pixmap = QPixmap.fromImage(image)
        pixmap = pixmap.scaled(
            self.video_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        if self.page == "xy" and self.btn_footprint.isChecked() and self.field_profile:
            x, y, rw, rh = self.field_profile["rect_px"]
            painter = QPainter(pixmap)
            painter.setPen(QPen(QColor("#00edff"), 1, Qt.DashLine))
            painter.drawRect(round(x*pixmap.width()/w), round(y*pixmap.height()/h),
                             round(rw*pixmap.width()/w), round(rh*pixmap.height()/h))
            painter.end()
        if self.roi is not None and self.show_roi.isChecked():
            x, y, width, height = self.roi
            painter = QPainter(pixmap)
            painter.setPen(QPen(QColor("#f1c54b"), 2))
            painter.drawRect(round(x * pixmap.width() / w), round(y * pixmap.height() / h),
                             round(width * pixmap.width() / w), round(height * pixmap.height() / h))
            painter.end()
        if not self.compare.isHidden():
            panel = self.scan_panel
            run = panel.runs.get(panel.active_run_id, {}).get("run", {})
            compare_saved = panel.selected_sample_id is not None and run.get("scan_kind") != "xy"
            rect = comparison_rect(w, h, run.get("roi") if compare_saved else self.roi)
            if compare_saved and (run.get("width"), run.get("height")) != (w, h):
                self.live_crop.setText("当前尺寸与选点不符")
            elif rect is not None:
                self.live_crop.setPixmap(QPixmap.fromImage(image.copy(rect)).scaled(
                    self.live_crop.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
            else:
                self.live_crop.setText("ROI 不可用")
            self.live_z.setText("当前 · " + ("选点 ROI" if (run.get("roi") if compare_saved else self.roi) else "中心局部"))
        mode = self.area_mode.currentIndex() if self.page in ("cal", "xy") else 0
        if (mode == 1 or mode == 2 and self.field_rect) and (w, h) == (
                self.camera_diagnostic_data.get("width"), self.camera_diagnostic_data.get("height")):
            points = cal.sights({"width": w, "height": h}, self.field_rect if mode == 2 else None)
            painter = QPainter(pixmap)
            if mode == 2:
                x, y, rw, rh = self.field_rect
                painter.setPen(QPen(QColor("#00edff"), 1, Qt.DashLine))
                painter.drawRect(round((x+.5)*pixmap.width()/w-.5), round((y+.5)*pixmap.height()/h-.5),
                                 round((rw-1)*pixmap.width()/w), round((rh-1)*pixmap.height()/h))
            for i, (u, v) in enumerate(points if mode == 2 else points[:1]):
                x = round((u+.5)*pixmap.width()/w-.5)
                y = round((v+.5)*pixmap.height()/h-.5)
                color = "#54ff89" if mode == 2 and self.xy_points[2][i] else "#00edff"
                for pen in (QPen(QColor("#111111"), 3), QPen(QColor(color), 1)):
                    painter.setPen(pen)
                    painter.drawLine(x-11, y, x+11, y)
                    painter.drawLine(x, y-11, x, y+11)
                if mode == 2:
                    painter.drawText(x+5 if i not in (1, 2) else x-16, y+18 if i < 2 else y-7, str(i+1))
            painter.end()
        self.video_label.setPixmap(pixmap)
        self.btn_roi.setEnabled(not self.scan_active and not self.closing)
        self.btn_field_box.setEnabled(not self.scan_active and not self.closing)
        if first:
            self.update_xy_controls()

    def refresh_preview(self):
        frame = self.camera_thread.take_preview_frame()
        if frame is not None and not self.closing:
            self.on_frame(frame)
            self.laplacian_thread.add_frame(frame)

    def closeEvent(self, event):
        if not self.closing:
            self.closing = True
            self.preview_timer.stop()
            self.stop_movement()
            self.scan_panel.shutdown()
            self.setEnabled(False)
        if self.scan_thread.isRunning():
            self.status_label.setText("正在等待当前任务和写盘收尾…")
            event.ignore()
            QTimer.singleShot(100, self.close)
            return
        if not self.workers_stopping:
            self.workers_stopping = True
            self.send_text("stop")
            self.laplacian_thread.stop_thread()
            self.control_thread.stop_thread()
        threads = (self.camera_thread, self.laplacian_thread, self.control_thread, self.scan_panel.file_thread)
        if any(thread.isRunning() for thread in threads):
            # 不销毁仍在运行的 QThread，也不在 GUI 主线程阻塞等待。
            self.status_label.setText("正在停止运动并关闭设备…")
            event.ignore()
            QTimer.singleShot(100, self.close)
            return
        QApplication.instance().removeEventFilter(self)
        event.accept()


def choose_settings():
    """G474 共用一个端口；旧 ASI/UNO 仍分别记住各自端口。"""
    saved = {}
    try:
        data = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            saved = data
    except (OSError, ValueError):
        pass  # 首次启动没有设置文件，或文件损坏时，仍允许手动选择。
    dialog = QDialog()
    dialog.setWindowTitle("启动设置")
    dialog.setMinimumWidth(530)
    layout = QVBoxLayout(dialog)
    note = QLabel(
        "XY 输入距离（mm），Z 输入步数（整数脉冲），两套单位暂不统一。\n"
        "G474 的 XY/Z 共用下方一个端口；一次只执行一个运动任务。\n"
        "Z 来源需明确选择；功能检测不代表 Z 实物接通。\n"
        "人工核对 Z 接线和当前位置后，点击“建立零参考”，不是机械回零。\n"
        "G474 连接后读取 XY 实际参数；需要时手动应用 5 mm/s、100 ms 默认值。\n"
        "Z 约 1000 脉冲/s，长按松开请求停止。\n"
        "兼容 PC 直连 ASI 和独立旧 UNO；旧 UNO 每段最多 50 步。\n"
        "串口和来源会记住；不启用 Z 时可单独控制 XY。\n"
        "连接前请关闭占用串口的其他程序。"
    )
    note.setWordWrap(True)
    layout.addWidget(note)
    form = QFormLayout()
    mode_box = QComboBox()
    mode_box.addItems(["0 - 5440 x 3648", "1 - 2736 x 1824", "2 - 1824 x 1216"])
    mode_box.setCurrentIndex(2)
    xy_box = QComboBox()
    z_box = QComboBox()
    ports = [port.device for port in list_ports.comports()]
    for box in (xy_box, z_box):
        box.setEditable(True)
        box.addItems([""] + ports)
        box.lineEdit().setPlaceholderText("留空不连接，也可输入 COM 口")
    for box, key in ((xy_box, "xy_port"), (z_box, "z_port")):
        if isinstance(saved.get(key), str):
            box.setCurrentText(saved[key])
    form.addRow("相机模式", mode_box)
    form.addRow("XY · G474 / ASI 串口", xy_box)
    form.addRow("Z · Arduino 串口", z_box)
    backend_box = QComboBox()
    backend_box.setObjectName("xyBackend")
    backend_box.addItem("G474 v1 → ASI（XY 迁移）", "g474")
    backend_box.addItem("PC 直连 ASI（兼容方式）", "asi")
    # 旧设置中的 ASI 串口继续显式显示为直连，避免静默切换物理链路。
    old_port = saved.get("xy_port")
    backend = saved.get("xy_backend", "asi" if isinstance(old_port, str) and old_port.strip() else "g474")
    backend_box.setCurrentIndex(max(0, backend_box.findData(backend)))
    form.addRow("XY 连接方式", backend_box)
    z_backend_box = QComboBox()
    z_backend_box.setObjectName("zBackend")
    z_backend_box.addItem("不启用 Z（可单独使用 XY）", "none")
    z_backend_box.addItem("共用 G474 端口（接线/参考需人工确认）", "g474")
    z_backend_box.addItem("旧 UNO · 独立串口（兼容方式）", "uno")
    old_z = saved.get("z_port")
    z_backend = saved.get("z_backend", "uno" if isinstance(old_z, str) and old_z.strip() else "none")
    z_backend_box.setCurrentIndex(max(0, z_backend_box.findData(z_backend)))
    form.addRow("Z 来源", z_backend_box)
    layout.addLayout(form)
    offline_box = QCheckBox("离线浏览（不连接相机与串口）")
    offline_box.setObjectName("offlineBrowse")
    def refresh_sources():
        if backend_box.currentData() != "g474" and z_backend_box.currentData() == "g474":
            z_backend_box.setCurrentIndex(z_backend_box.findData("none"))
        use_uno = z_backend_box.currentData() == "uno"
        form.labelForField(z_box).setVisible(use_uno)
        z_box.setVisible(use_uno)
        form.labelForField(xy_box).setText("G474 共用串口" if backend_box.currentData() == "g474" else "ASI 串口")
        for box in (mode_box, xy_box, z_box, backend_box, z_backend_box):
            box.setEnabled(not offline_box.isChecked())
    backend_box.currentIndexChanged.connect(refresh_sources)
    z_backend_box.currentIndexChanged.connect(refresh_sources)
    offline_box.toggled.connect(refresh_sources)
    refresh_sources()
    layout.addWidget(offline_box)
    buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
    buttons.button(QDialogButtonBox.Ok).setText("启动")
    buttons.button(QDialogButtonBox.Cancel).setText("取消")
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)
    while dialog.exec_() == QDialog.Accepted:
        if offline_box.isChecked():
            # 离线进入不改写已经记住的串口，也不把它们传给设备。
            return mode_box.currentIndex(), "", "", True, backend_box.currentData(), "none"
        xy_port = xy_box.currentText().strip().upper()
        z_port = z_box.currentText().strip().upper() if z_backend_box.currentData() == "uno" else ""
        if xy_port and xy_port == z_port:
            QMessageBox.warning(dialog, "串口重复", "XY 和 Z 是不同设备，请选择不同的串口。")
            continue
        try:
            SETTINGS_PATH.write_text(
                json.dumps({**saved, "xy_port": xy_port,
                            "xy_backend": backend_box.currentData(), "z_backend": z_backend_box.currentData(),
                            "z_port": z_box.currentText().strip().upper()}, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
        except OSError as e:
            QMessageBox.warning(dialog, "设置未保存", f"本次仍可启动，但无法记住串口号：{e}")
        return mode_box.currentIndex(), xy_port, z_port, False, backend_box.currentData(), z_backend_box.currentData()
    return None


def main(calibration=False):
    app = QApplication(sys.argv)
    settings = choose_settings()
    if settings is None:
        return
    lock = QLockFile(QDir.tempPath() + "/origami-microscope-devices.lock")
    lock.setStaleLockTime(0)
    if not settings[3] and not lock.tryLock():
        QMessageBox.warning(None, "设备占用", "请使用已打开窗口的“视野标定”，或关闭它后再启动。")
        return
    window = MainWindow(*settings)
    if calibration and not window.offline:
        window.area_mode.setCurrentIndex(2)
        window.setWindowTitle("人工视野标定 · 显微成像与 XYZ 控制")
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
