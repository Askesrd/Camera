# main.py
# GUI：左侧操作，右上状态，右下图像。阻塞的硬件操作仍放在工作线程里。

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
    QRubberBand, QSplitter, QWidget,
)
from serial.tools import list_ports

from Camera import CameraThread, SAVE_DIR
from Laplacian import LaplacianThread
from Control import (
    ControlThread, MAX_XY_MOVE_MM, MAX_Z_MOVE_STEPS, check_z_target,
)
from G474 import XY_DEFAULT_SPEED_MM_S, XY_MAX_SPEED_MM_S
from Scan import (ScanThread, make_scan_plan, point_target, make_fine_source, check_fine_scan,
                  best_focus_point, make_xy_focus, check_xy_focus, make_xy_job, same_xy_route, check_xy_plan_position)
from ScanView import ScanPanel, XYRouteView, roi_from_drag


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
        self.xy_preview_plan = None
        self.xy_route_dialog = None
        self.xy_points = {1: [None]*4, 2: [None]*5}
        self.field_rect = self.field_profile = self.field_fit = None
        self.pending_point = self.last_revisit = None
        self.workers_stopping = False
        self.camera_diagnostic_data = {}
        self.current_frame = None
        self.roi = None
        self.roi_start = None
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
        self.setStyleSheet("""
            QGroupBox { font-weight: bold; margin-top: 10px; padding-top: 8px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; }
            QPushButton { min-height: 22px; }
            QDoubleSpinBox, QSpinBox { min-height: 24px; }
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
        self.focus_label.setStyleSheet("font-size: 18px; font-weight: bold; color: #205782;")
        self.control_label = QLabel("XY：等待连接\nZ：等待连接")
        status_group = QGroupBox("状态")
        status_layout = QVBoxLayout(status_group)
        status_layout.setSpacing(4)
        for label in (self.status_label, self.camera_status_label, self.info_label,
                      self.control_label):
            label.setWordWrap(True)
            label.setTextFormat(Qt.PlainText)
            status_layout.addWidget(label)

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
        self.exposure_box.setFixedWidth(230)
        self.exposure_box.setMinimumHeight(38)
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
        exposure_layout = QHBoxLayout()
        exposure_layout.addWidget(QLabel("曝光时间"))
        exposure_layout.addWidget(self.exposure_box)
        exposure_layout.addWidget(self.auto_exposure)
        exposure_layout.addStretch()
        status_layout.addLayout(exposure_layout)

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
        gain_layout = QHBoxLayout()
        gain_layout.addWidget(QLabel("增益"))
        gain_layout.addWidget(self.gain_box)
        gain_layout.addWidget(self.camera_diagnostic, stretch=1)
        status_layout.addLayout(gain_layout)

        control_panel = QWidget()
        control_panel.setFixedWidth(280)
        controls = QVBoxLayout(control_panel)
        controls.setContentsMargins(8, 4, 8, 4)
        units_label = QLabel("XYZ 控制\nXY：距离（mm） · Z：步数")
        units_label.setStyleSheet("font-size: 16px; font-weight: bold;")
        controls.addWidget(units_label)

        # 参照 ASI Console：八方向长按区，下面分别设置 X/Y 速度。
        xy_group = QGroupBox("XY  /  ASI")
        xy_layout = QVBoxLayout(xy_group)
        xy_layout.setSpacing(4)
        arrows = QGridLayout()
        for row, column, text, dx, dy in (
            (0, 0, "↖", -1, 1), (0, 1, "↑", 0, 1), (0, 2, "↗", 1, 1),
            (1, 0, "←", -1, 0),                         (1, 2, "→", 1, 0),
            (2, 0, "↙", -1, -1), (2, 1, "↓", 0, -1), (2, 2, "↘", 1, -1),
        ):
            button = QPushButton(text)
            button.setFixedHeight(40)
            button.setStyleSheet("font-size: 28px; font-weight: bold; padding: 0;")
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
        speed_title = QLabel("速度输入 / mm/s（最高 8）" if xy_backend == "g474" else "速度输入 / mm/s")
        speed_title.setAlignment(Qt.AlignCenter)
        xy_layout.addWidget(speed_title)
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
        xy_layout.addLayout(speed_grid)
        self.btn_xy_defaults = QPushButton("应用默认 · 5 mm/s / 100 ms")
        self.btn_xy_defaults.setVisible(xy_backend == "g474")
        self.btn_xy_defaults.setToolTip("设置并核对 X、Y 两轴的速度和加减速时间")
        self.btn_xy_defaults.clicked.connect(lambda: self.control_thread.send_command("xy_defaults", "XY"))
        xy_layout.addWidget(self.btn_xy_defaults)
        xy_layout.addWidget(QLabel("单次距离"))
        distance_grid = QGridLayout()
        for row, axis in enumerate(("X", "Y")):
            amount = QDoubleSpinBox()
            amount.setDecimals(4)
            amount.setRange(0.0001, MAX_XY_MOVE_MM)
            amount.setSingleStep(0.1)
            amount.setValue(0.1)
            amount.setPrefix(axis + "  ")
            amount.setSuffix(" mm")
            self.axis_inputs[axis] = amount
            distance_grid.addWidget(amount, row, 0)
            for column, direction in enumerate((-1, 1), start=1):
                sign = "−" if direction < 0 else "+"
                button = QPushButton(f"{axis}{sign} 单次")
                button.clicked.connect(
                    lambda checked=False, a=axis, d=direction:
                    self.control_thread.send_command("move", a, d * self.axis_inputs[a].value())
                )
                distance_grid.addWidget(button, row, column)
                self.motion_buttons.append((button, axis))
        xy_layout.addLayout(distance_grid)
        self.btn_xy_check = QPushButton("重新核对 / 重连 XY")
        self.btn_xy_check.clicked.connect(lambda: self.control_thread.send_command("xy_check", "XY"))
        xy_layout.addWidget(self.btn_xy_check)
        controls.addWidget(xy_group)

        # 两种取点共用手动 XY 和相机。标定有效区与评分 ROI 独立。
        self.field_group = QGroupBox("XY 范围与视野")
        fg = QGridLayout(self.field_group)
        self.area_mode = QComboBox()
        self.area_mode.addItems(["手填扫描范围", "中心准星 · 取样品四角", "标定视野 · 同一特征"])
        fg.addWidget(self.area_mode, 0, 0, 1, 2)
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
        controls.addWidget(self.field_group)

        # Z 保留原来的步数和短段长按，不换算成毫米。
        z_group = QGroupBox("Z 轴  /  G474" if z_backend == "g474" else "Z 轴  /  Arduino")
        z_grid = QGridLayout(z_group)
        amount = QSpinBox()
        amount.setRange(1, MAX_Z_MOVE_STEPS)
        amount.setValue(200)
        amount.setSuffix(" 步")
        self.axis_inputs["Z"] = amount
        z_grid.addWidget(amount, 0, 0, 1, 2)
        for column, direction in enumerate((-1, 1)):
            sign = "−" if direction < 0 else "+"
            step_button = QPushButton(f"Z{sign} 单次")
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
            z_grid.addWidget(step_button, 1, column)
            z_grid.addWidget(hold_button, 2, column)
            self.motion_buttons.extend(((step_button, "Z"), (hold_button, "Z")))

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
        controls.addWidget(z_group)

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
        scan_grid.addWidget(self.sample_name, 3, 0, 1, 2)
        self.scan_output = QLineEdit(str(SAVE_DIR))
        self.scan_output.setToolTip("扫描数据目录；每条曲线使用唯一 Run，不覆盖旧数据")
        self.btn_scan_output = QPushButton("目录…")
        self.btn_scan_output.clicked.connect(self.choose_scan_output)
        scan_grid.addWidget(self.scan_output, 4, 0)
        scan_grid.addWidget(self.btn_scan_output, 4, 1)
        self.btn_roi = QPushButton("框选 ROI")
        self.btn_roi.setCheckable(True)
        self.btn_roi.toggled.connect(self.on_roi_mode)
        self.btn_full_roi = QPushButton("使用全图")
        self.btn_full_roi.clicked.connect(self.use_full_roi)
        scan_grid.addWidget(self.btn_roi, 5, 0)
        scan_grid.addWidget(self.btn_full_roi, 5, 1)
        self.roi_label = QLabel("ROI：全图")
        self.roi_label.setWordWrap(True)
        scan_grid.addWidget(self.roi_label, 6, 0, 1, 2)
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
        scan_grid.addWidget(self.btn_scan, 9, 0, 1, 2)
        self.scan_status = QLabel("扫描：空闲")
        self.scan_status.setWordWrap(True)
        self.scan_status.setTextFormat(Qt.PlainText)
        scan_grid.addWidget(self.scan_status, 10, 0, 1, 2)
        self.btn_history = QPushButton("加载历史扫描…")
        self.btn_history.clicked.connect(self.open_history)
        scan_grid.addWidget(self.btn_history, 11, 0, 1, 2)
        self.scan_inputs = [self.scan_a, self.scan_b, self.scan_interval, self.scan_settle,
            self.sample_name, self.scan_output, self.btn_scan_output, self.btn_roi,
            self.btn_full_roi, self.btn_clear_fine]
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
            box.setKeyboardTracking(False)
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
        self.btn_xy_best = QPushButton("选择本轮 Z 最高分点")
        self.btn_xy_best.setToolTip("只选中有效最高分点；再点“返回此位置”才移动")
        self.btn_xy_best.clicked.connect(self.select_best_z)
        self.btn_xy_focus = QPushButton("确认当前 Z 固定")
        self.btn_xy_focus.clicked.connect(self.confirm_fixed_z)
        self.xy_focus_label = QLabel("先 Z 扫描 → 选择最高分点 → 回位 → 确认固定 Z")
        self.xy_focus_label.setWordWrap(True)
        self.xy_focus_label.setTextFormat(Qt.PlainText)
        xy_scan_grid.addWidget(self.btn_xy_best, 8, 0, 1, 2)
        xy_scan_grid.addWidget(self.btn_xy_focus, 9, 0, 1, 2)
        xy_scan_grid.addWidget(self.xy_focus_label, 10, 0, 1, 2)
        self.btn_xy_preview = QPushButton("预览 XY 路线")
        self.btn_xy_preview.clicked.connect(self.preview_xy_route)
        self.xy_range_confirm = QCheckBox("已确认区域、路径和本轮容差")
        self.xy_range_confirm.setToolTip("矩形内及到首点路径须可用；容差和停稳是试采设置，待实测")
        self.xy_range_confirm.toggled.connect(self.update_xy_controls)
        self.btn_xy_scan = QPushButton("开始 XY 蛇形采集")
        self.btn_xy_scan.clicked.connect(self.start_xy_scan)
        xy_scan_grid.addWidget(self.btn_xy_preview, 11, 0, 1, 2)
        xy_scan_grid.addWidget(self.xy_range_confirm, 12, 0, 1, 2)
        xy_scan_grid.addWidget(self.btn_xy_scan, 13, 0, 1, 2)
        controls.addWidget(xy_scan_group)

        self.btn_position = QPushButton("刷新 XY 状态与位置" if xy_backend == "g474" else "刷新 XY 位置")
        self.btn_position.clicked.connect(lambda: self.control_thread.send_command("position"))
        self.motion_buttons.append((self.btn_position, "X"))
        controls.addWidget(self.btn_position)

        focus_group = QGroupBox("实时清晰度 · Laplacian")
        focus_layout = QVBoxLayout(focus_group)
        focus_layout.setContentsMargins(10, 14, 10, 8)
        focus_layout.addWidget(self.focus_label)
        controls.addWidget(focus_group)
        self.btn_stop = QPushButton("停止当前运动  /  Esc")
        self.btn_stop.setStyleSheet("background: #fbe5e5; color: #9d2525; font-weight: bold;")
        self.btn_stop.setMinimumHeight(32)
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
        controls.addWidget(self.btn_quit)
        controls.addStretch()

        # 左侧允许滚动，较小屏幕仍能访问采集和退出按钮。
        control_scroll = QScrollArea()
        self.control_scroll = control_scroll
        control_scroll.setWidgetResizable(True)
        control_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        control_scroll.setFixedWidth(304)
        control_scroll.setWidget(control_panel)
        left_layout = QVBoxLayout()
        left_layout.setSpacing(6)
        left_layout.addWidget(control_scroll, stretch=1)
        left_layout.addWidget(self.btn_stop)  # 固定在滚动区外，任何位置都能停止

        right_layout = QVBoxLayout()
        right_layout.addWidget(status_group)
        self.scan_panel = ScanPanel()
        self.scan_panel.selection_changed.connect(self.update_record_actions)
        self.scan_panel.btn_revisit.clicked.connect(self.return_selected_point)
        self.scan_panel.btn_fine_scan.clicked.connect(self.prepare_fine_scan)
        self.scan_panel.btn_expand.toggled.connect(self.video_label.setHidden)
        self.scan_panel.hide()
        self.image_splitter = QSplitter(Qt.Vertical)
        self.image_splitter.addWidget(self.video_label)
        self.image_splitter.addWidget(self.scan_panel)
        self.image_splitter.setStretchFactor(0, 2)
        self.image_splitter.setStretchFactor(1, 1)
        right_layout.addWidget(self.image_splitter, stretch=1)
        layout = QHBoxLayout()
        layout.addLayout(left_layout)
        layout.addLayout(right_layout, stretch=1)
        central = QWidget()
        central.setLayout(layout)
        self.setCentralWidget(central)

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
        self.change_area_mode()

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
        self.exposure_connected = True
        with QSignalBlocker(self.auto_exposure), QSignalBlocker(self.exposure_box):
            self.auto_exposure.setChecked(auto)
            if first_read:
                self.exposure_box.setSpecialValueText("")
                self.exposure_box.setRange(minimum, maximum)
            # 手动编辑期间保留文字、选区和光标；回车/失焦时才提交。
            if auto or first_read or not self.exposure_box.hasFocus():
                self.exposure_box.setValue(milliseconds)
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
        if self.z_snapshot and any(self.z_snapshot.get(k) != position.get(k) for k in
                ("z_command_steps", "z_reference_id", "view_context_id", "z_position_valid")):
            self.last_revisit = None
            if not self.scan_active:
                self.xy_focus_source = None
        self.z_snapshot = position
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
        self.pending_point = None
        self.btn_field_box.setChecked(False)
        self.btn_roi.setChecked(False)
        self.xy_focus_source = None
        if self.area_mode.currentIndex():
            self.scan_panel.btn_expand.setChecked(False)
        self.show_points()
        self.clear_xy_preview()
        self.update_scan_plan()

    def invalidate_points(self, reason):
        if self.pending_point or any(any(points) for points in self.xy_points.values()):
            self.pending_point = self.field_fit = None
            self.xy_points = {1: [None]*4, 2: [None]*5}
            self.xy_focus_source = None
            self.show_points()
            self.field_message.setText(reason)
        self.xy_preview_plan = None
        self.xy_range_confirm.setChecked(False)
        if self.xy_route_dialog:
            self.xy_route_dialog.close()

    def clear_points(self):
        mode = self.area_mode.currentIndex()
        if not mode:
            return
        self.pending_point = None
        self.xy_points[mode] = [None] * len(self.xy_points[mode])
        if mode == 1:
            self.xy_focus_source = None
        else:
            self.field_fit = None
        self.show_points()
        self.clear_xy_preview()

    def change_magnification(self):
        self.field_confirm.setChecked(False)
        self.last_revisit = self.xy_focus_source = None
        self.invalidate_points("倍率标识已变，请重新取点")
        self.clear_xy_preview()

    def show_points(self):
        mode = self.area_mode.currentIndex()
        points = self.xy_points.get(mode, [])
        names = ("左上", "右上", "右下", "左下", "中心") if mode == 2 else ("角 1", "角 2", "角 3", "角 4")
        for i, button in enumerate(self.point_buttons):
            button.setVisible(i < len(points))
            if i < len(points):
                p = points[i]
                button.setText(("重录" if p else "记录") + names[i])
                button.setToolTip(f"X {p['xy_mm']['x_mm']:.4f}  Y {p['xy_mm']['y_mm']:.4f} mm" if p else "重新查询双轴坐标")
        for w in (self.btn_field_box, self.btn_field_save):
            w.setVisible(mode == 2)
        for w in (self.btn_field_load, self.btn_field_remove):
            w.setVisible(mode != 2)
        self.btn_points_clear.setVisible(bool(mode))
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
                            "请手动靠近首点，在矩形内做 Z 扫描，再选峰回位。")
            if points and not all(points):
                note += f"\n已记录 {sum(p is not None for p in points)} / {len(points)}"
        except (ValueError, KeyError, TypeError) as error:
            note = str(error)
        self.field_message.setText(note)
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
            else:
                self.xy_focus_source = None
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
            self.xy_focus_source = None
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
        if self.xy_route_dialog is not None:
            self.xy_route_dialog.close()
        if hasattr(self, "xy_range_confirm"):
            self.xy_range_confirm.setChecked(False)
            self.update_xy_controls()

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
        mode = self.area_mode.currentIndex()
        self.field_group.setEnabled(idle and not self.pending_point)
        self.btn_field_save.setEnabled(bool(self.field_fit))
        self.btn_field_box.setEnabled(self.current_frame is not None)
        for i, button in enumerate(self.point_buttons):
            button.setEnabled(not self.control_busy and self.current_frame is not None and not self.camera_locked
                              and not self.btn_field_box.isChecked() and (i != 4 or all(self.xy_points[2][:4])))
        for widget in (self.field_confirm, self.overlap, self.field_info):
            widget.setVisible(mode != 2 and self.field_profile is not None)
        self.btn_field_remove.setEnabled(self.field_profile is not None)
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
            self.field_info.setText(text)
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
        self.btn_xy_preview.setEnabled(idle and bool(self.camera_diagnostic_data.get("width")))
        if self.xy_preview_plan and not self.scan_active:
            p = self.control_thread.position_snapshot()
            if (self.xy_preview_plan["xy_start_context"] != [p.get(k) for k in
                    ("xy_connection_id", "xy_coordinate_id", "view_context_id")]
                    or self.xy_preview_plan["xy_start_mm"] != p.get("xy_position_mm")):
                self.clear_xy_preview()
        self.xy_range_confirm.setEnabled(idle and self.xy_preview_plan is not None)
        active = self.scan_panel.runs.get(self.scan_panel.active_run_id)
        z_selected = bool(active and active["run"].get("scan_kind", "z") == "z")
        self.btn_xy_best.setEnabled(idle and z_selected and not self.control_busy)
        self.btn_xy_focus.setEnabled(idle and z_selected and not self.control_busy and not self.camera_locked)
        if self.scan_active and self.scan_thread.task_kind == "xy_scan":
            self.btn_xy_scan.setEnabled(False)
            fixed = (self.xy_focus_source or {}).get("target_steps", "未确认")
            self.xy_focus_label.setText(f"本轮固定 Z：{fixed} 脉冲 · XY 采集中")
            return
        ready = False
        focus_text = ""
        try:
            position = self.control_thread.position_snapshot()
            check_xy_focus(self.xy_focus_source, position)
            focus_text = f"已确认固定 Z：{self.xy_focus_source['target_steps']:+d} 脉冲\n"
            if self.xy_preview_plan is None:
                raise ValueError("请先预览 XY 路线")
            if not same_xy_route(self.xy_plan_from_inputs(), self.xy_preview_plan):
                raise ValueError("参数已改变，请重新预览路线")
            check_xy_plan_position(self.xy_preview_plan, position, position["xy_connection_id"])
            ready = (self.xy_range_confirm.isChecked() and not self.control_busy and not self.camera_locked
                     and position["control_owner"] == "manual" and self.exposure_connected and self.gain_connected)
            self.xy_focus_label.setText(f"已确认固定 Z：{self.xy_focus_source['target_steps']:+d} 脉冲\n"
                                       f"{self.xy_preview_plan['rows']} 行 × {self.xy_preview_plan['columns']} 列")
        except (ValueError, KeyError, TypeError) as error:
            self.xy_focus_label.setText(focus_text + str(error))
        self.btn_xy_scan.setEnabled(idle and ready)

    def select_best_z(self):
        try:
            entry, _ = self.record_action_context()
            record = best_focus_point(entry["run"], entry["records"].values())
            self.scan_panel.select_point(record["sample_id"])
            self.scan_status.setText(f"已选择本轮最高分点：Z {record['target_steps']:+d}；点击“返回此位置”才移动")
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText("最高分点未选择：" + str(error))

    def confirm_fixed_z(self):
        try:
            entry, position = self.record_action_context()
            source = make_xy_focus(entry["run"], entry["records"].values(), position, self.last_revisit)
            selected = self.scan_panel.selected_sample_id
            if selected != source["sample_id"]:
                raise ValueError("请先显式选择本轮最高分点并核对当前画面")
            if self.area_mode.currentIndex() == 1:
                cal.corner_bounds(self.xy_points[1], cal.point_context(position, self.camera_diagnostic_data))
                if source["corner_ids"] != [p["request_id"] for p in self.xy_points[1]]:
                    raise ValueError("请先取完四角，再靠近首点做 Z 扫描")
            if (self.area_mode.currentIndex() == 1 or self.field_profile) and not source["explicit_revisit"]:
                raise ValueError("请先点击“返回此位置”完成显式回位")
            self.xy_focus_source = source
            self.xy_focus_label.setToolTip(f"来源：{source['run_id']}\n点号：{source['sample_id']}\n最高分：{source['focus_score']}")
            self.scan_status.setText(f"已确认 Z {source['target_steps']:+d} 固定；XY 采集中不发送 Z 运动")
        except (ValueError, KeyError, TypeError) as error:
            self.xy_focus_source = None
            self.scan_status.setText("固定 Z 未确认：" + str(error))
        self.update_xy_controls()

    def preview_xy_route(self):
        self.clear_xy_preview()
        try:
            plan = self.xy_plan_from_inputs()
        except (ValueError, KeyError, TypeError) as error:
            self.xy_focus_label.setText("XY 路线无效：" + str(error))
            return
        self.xy_preview_plan = copy.deepcopy(plan)
        self.xy_range_confirm.setChecked(False)
        if self.xy_route_dialog is not None:
            self.xy_route_dialog.close()
        dialog = QDialog(self)
        dialog.setWindowTitle("XY 蛇形路线预览（不移动）")
        dialog.resize(720, 570)
        layout = QVBoxLayout(dialog)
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
        duration = ("缺少速度、起点或曝光，无法估时" if not plan["estimate"] else
                    f"粗估 {plan['estimate']['seconds']:.1f} s，按轴速、停稳、曝光等待及三帧估算，不含加减速、通信和写盘")
        summary = QLabel(f"{plan['rows']} 行 × {plan['columns']} 列，共 {plan['target_count']} 张\n"
            f"X {plan['x_min_mm']:.4f}…{plan['x_max_mm']:.4f} mm，步长 {plan['x_step_mm']:.4f} mm\n"
            f"Y {plan['y_min_mm']:.4f}…{plan['y_max_mm']:.4f} mm，步长 {plan['y_step_mm']:.4f} mm\n"
            f"末段 X / Y {end} mm。{coverage}\n{duration}\n"
            f"首段 {origin} → ({first['x_mm']:.4f}, {first['y_mm']:.4f}) mm\n"
            "请确认首段路径和整个台轴矩形均无障碍。四角外接矩形可能包含样品外区域，画幅覆盖不代表可安全通行。")
        summary.setWordWrap(True)
        layout.addWidget(summary)
        route = XYRouteView()
        route.setMinimumHeight(210)
        route.setMaximumHeight(900)
        route.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        route.setToolTip("平面投影示意，首段按起点和目标连线表示。请核实整个矩形及到首点的路径。")
        route.targets = copy.deepcopy(plan["targets"])
        route.preview = plan
        route.caption = "蛇形顺序 · 橙线为首段示意 · 蓝框为首点有效画幅（已标定时）· 青色为取样角"
        layout.addWidget(route, stretch=1)
        close = QDialogButtonBox(QDialogButtonBox.Close)
        close.button(QDialogButtonBox.Close).setText("关闭")
        close.rejected.connect(dialog.close)
        layout.addWidget(close)
        self.xy_route_dialog = dialog
        dialog.show()
        self.update_xy_controls()

    def start_xy_scan(self):
        if self.scan_active or self.closing or self.offline:
            return
        try:
            plan = self.xy_plan_from_inputs()
            if not same_xy_route(plan, self.xy_preview_plan) or not self.xy_range_confirm.isChecked():
                raise ValueError("请先预览路线并确认区域、路径和位置容差")
            position = self.control_thread.position_snapshot()
            check_xy_focus(self.xy_focus_source, position)
            check_xy_plan_position(plan, position, position["xy_connection_id"])
            if not self.scan_output.text().strip():
                raise ValueError("请先选择输出目录")
            config = {key: box.value() for key, box in self.xy_scan_boxes.items()}
            config.update(plan, field_confirmed=self.field_confirm.isChecked(),
                          xy_camera=copy.deepcopy(self.camera_diagnostic_data))
            config.update(position=position, focus_source=copy.deepcopy(self.xy_focus_source), range_confirmed=True,
                settle_ms=self.xy_settle.value(), width=self.camera_diagnostic_data.get("width", 0),
                height=self.camera_diagnostic_data.get("height", 0), roi=copy.deepcopy(self.roi),
                mode=self.camera_thread.mode, sample_name=self.sample_name.text().strip(),
                output_dir=self.scan_output.text().strip(), exposure_us=round(self.exposure_box.value() * 1000),
                gain_percent=self.gain_box.value())
            if not self.scan_thread.configure(config, "xy_scan"):
                raise ValueError("上一次任务尚未收尾")
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText("XY 采集未开始：" + str(error))
            return
        if self.xy_route_dialog is not None:
            self.xy_route_dialog.close()
        self.btn_roi.setChecked(False)
        self.scan_active = True
        self.on_capture_lock(self.camera_locked)
        self.update_controls(self.control_busy)
        self.scan_status.setText("XY 采集：正在预检，尚未移动")
        self.scan_thread.start()

    def record_action_context(self):
        if self.offline or self.closing:
            raise ValueError("离线浏览或正在关闭，不能定位")
        if self.scan_active or self.control_busy or self.camera_locked:
            raise ValueError("当前任务尚未结束")
        position = self.control_thread.position_snapshot()
        if (not self.z_ready or position.get("motion_busy")
                or position.get("control_owner") != "manual"):
            raise ValueError("Z 未连接或控制权正由其他任务持有")
        entry = self.scan_panel.runs.get(self.scan_panel.active_run_id)
        if entry is None:
            raise ValueError("请先选择扫描曲线")
        if entry["run"].get("scan_kind", "z") != "z":
            raise ValueError("XY 图块只供查看和导出；Z 回位请选择 Z 扫描曲线")
        check_z_target(position, reference=entry["run"])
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
            target = point_target(entry["run"], record)
            check_z_target(position, target, entry["run"])
            panel.btn_revisit.setEnabled(True)
            hint = f"当前 {position['z_command_steps']:+d} → 目标 {target:+d} 脉冲 · 直接回位"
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

    def return_selected_point(self):
        try:
            entry, position = self.record_action_context()
            record = self.scan_panel.records.get(self.scan_panel.selected_sample_id)
            if record is None:
                raise ValueError("请先选中一个采样点")
            target = point_target(entry["run"], record)
            check_z_target(position, target, entry["run"])
            config = {"source_run": entry["run"], "record": record, "position": position,
                      "settle_ms": self.scan_settle.value(), "approach_steps": 0}
            if not self.scan_thread.configure(config, kind="revisit"):
                raise ValueError("上一次任务尚未收尾")
        except (ValueError, KeyError, TypeError) as error:
            self.scan_status.setText("回位未开始：" + str(error))
            self.update_record_actions()
            return
        self.btn_roi.setChecked(False)
        self.scan_panel.btn_expand.setChecked(False)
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
        self.sample_name.setText(str(run.get("sample_name") or ""))
        self.fine_source_label.setText("精扫来源：" + source["run_id"])
        self.fine_source_label.setToolTip(f"{source['run_id']}\nA {a:+d} → B {b:+d} 脉冲；参考和视野保持一致")
        self.fine_source_widget.show()
        self.control_scroll.ensureWidgetVisible(self.scan_a)
        self.btn_roi.setChecked(False)
        if self.current_frame is not None:
            self.on_frame(self.current_frame)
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
        if not self.closing and self.scan_panel.choose_history(str(SAVE_DIR)):
            self.scan_panel.show()
            self.image_splitter.setSizes([260, 400])
            if self.height() < 740:
                self.scan_panel.btn_expand.setChecked(True)

    def on_roi_mode(self, checked):
        if checked:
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
        if self.current_frame is not None:
            self.on_frame(self.current_frame)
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
            if self.area_mode.currentIndex() == 1:
                position = self.control_thread.position_snapshot()
                bounds = cal.corner_bounds(self.xy_points[1], cal.point_context(position, self.camera_diagnostic_data))
                check_xy_plan_position({**bounds, "targets": [{"x_mm": bounds["x_min_mm"], "y_mm": bounds["y_min_mm"]}]},
                                       position, position["xy_connection_id"])
                config["xy_corner_ids"] = [p["request_id"] for p in self.xy_points[1]]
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
        title = {"revisit": "回位：", "xy_scan": "XY 采集："}.get(self.scan_thread.task_kind, "扫描：")
        self.scan_status.setText(title + names.get(state, state))

    def on_scan_prepared(self, payload):
        self.scan_panel.begin_run(payload)
        if self.scan_panel.isHidden():
            self.scan_panel.show()
            self.image_splitter.setSizes([280, 380])
            if self.height() < 740:
                self.scan_panel.btn_expand.setChecked(True)

    def on_scan_result(self, result):
        self.last_revisit = None
        self.xy_focus_source = None
        if result.get("kind") == "revisit":
            if result["status"] == "completed" and result.get("source_run_id") and type(result.get("sample_id")) is int:
                self.last_revisit = (result["source_run_id"], result["sample_id"])
            name = {"completed": "完成", "cancelled": "已取消", "failed": "失败"}[result["status"]]
            target = result.get("target_steps")
            target_text = f"{target:+d}" if type(target) is int else "未确认"
            preview_note = ("请对照实时预览" if self.exposure_connected else "相机未连接，当前没有新的实时画面")
            self.scan_status.setText(f"回位{name}，目标 {target_text} 脉冲\n" +
                (result.get("cleanup_error") or result.get("error") or f"指令位置已确认；{preview_note}，未补偿反向间隙"))
            self.scan_status.setToolTip(str(result.get("source_run_id")))
            return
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
            self.scan_status.setText(("回位" if self.scan_thread.task_kind == "revisit" else "扫描") + "：正在停止，等待当前动作收尾")
        self.end_jog(stop=False)
        self.control_thread.stop_motion()
        self.camera_thread.cancel_capture()
        self.on_text("已请求全局停止，等待控制器确认" if self.control_thread.z_backend == "g474"
                     else "已请求停止；Z 将走完当前短段后停止")

    def eventFilter(self, watched, event):
        if watched is self.video_label and event.type() == QEvent.Resize and self.current_frame is not None:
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
                        self.roi_label.setText("ROI：" + ", ".join(map(str, self.roi)) + "（原图像素）")
                        self.clear_xy_preview()
                except ValueError as error:
                    (self.field_message if self.btn_field_box.isChecked() else self.roi_label).setText(str(error))
                self.btn_roi.setChecked(False)
                self.btn_field_box.setChecked(False)
                self.on_frame(self.current_frame)
                self.update_scan_plan()
                return True
        if event.type() == QEvent.MouseButtonPress and event.button() == Qt.LeftButton:
            self.jog_needs_press = False
        if event.type() == QEvent.KeyPress and event.key() == Qt.Key_Space and not event.isAutoRepeat():
            self.jog_needs_press = False
        if event.type() == QEvent.KeyPress and event.key() == Qt.Key_Escape:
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
        if self.roi is not None:
            x, y, width, height = self.roi
            painter = QPainter(pixmap)
            painter.setPen(QPen(QColor("#f1c54b"), 2))
            painter.drawRect(round(x * pixmap.width() / w), round(y * pixmap.height() / h),
                             round(width * pixmap.width() / w), round(height * pixmap.height() / h))
            painter.end()
        mode = self.area_mode.currentIndex()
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
        QMessageBox.warning(None, "设备占用", "请使用已打开窗口的“XY 范围与视野”，或关闭它后再启动。")
        return
    window = MainWindow(*settings)
    if calibration and not window.offline:
        window.area_mode.setCurrentIndex(2)
        window.setWindowTitle("人工视野标定 · 显微成像与 XYZ 控制")
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
