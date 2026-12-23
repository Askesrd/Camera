"""主窗口的控件与布局。业务动作由 MainWindow 接收，设备操作不在这里执行。"""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout,
    QLabel, QLineEdit, QPushButton, QRubberBand, QScrollArea, QSizePolicy,
    QSlider, QSpinBox, QSplitter, QVBoxLayout, QWidget,
)

from Camera import SAVE_DIR
from Control import MAX_XY_MOVE_MM, MAX_Z_MOVE_STEPS
from G474 import XY_DEFAULT_SPEED_MM_S
from ScanView import ScanPanel
from SessionBar import SessionBar


def build_workspace(window, xy_backend, z_backend):
    window.setStyleSheet("""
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
    camera_group, capture_group = build_camera(window)
    control_panel = QWidget()
    control_panel.setObjectName("controls")
    controls = QVBoxLayout(control_panel)
    controls.setContentsMargins(6, 8, 6, 8)
    controls.setSpacing(5)
    window.xy_tabs = QWidget()
    tabs = QHBoxLayout(window.xy_tabs)
    tabs.setContentsMargins(5, 2, 5, 2)
    window.btn_corners = QPushButton("四角取区")
    window.btn_route = QPushButton("路线设置")
    for button, stage in ((window.btn_corners, "area"), (window.btn_route, "route")):
        button.setCheckable(True)
        button.clicked.connect(lambda checked, s=stage: window.switch_page("xy", s))
        tabs.addWidget(button)
    controls.addWidget(window.xy_tabs)
    speed_group = build_xy_controls(window, controls, xy_backend)
    build_field(window, controls)
    build_z_controls(window, controls, z_backend)
    build_xy_scan(window, controls)
    controls.addWidget(camera_group)
    controls.addWidget(speed_group)
    window.btn_stop = QPushButton("■  停止   Esc")
    window.btn_stop.setStyleSheet("background:#fff1f0; color:#aa2934; font-weight:bold; border:1px solid #e8b7ba;")
    window.btn_stop.setMinimumHeight(34)
    window.btn_stop.clicked.connect(window.stop_movement)
    controls.addWidget(capture_group)
    window.btn_quit = QPushButton("退出")
    window.btn_quit.clicked.connect(window.close)
    controls.addStretch()
    window.manual_groups = (camera_group, speed_group, capture_group)
    for button in (window.btn_scan, window.btn_xy_scan, window.btn_xy_focus, window.btn_to_z):
        button.setProperty("primary", True)

    # 左侧允许滚动，较小屏幕仍能访问采集和退出按钮。
    control_scroll = QScrollArea()
    window.control_scroll = control_scroll
    control_scroll.setWidgetResizable(True)
    control_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    for box in (window.scan_a, window.scan_b, *window.axis_inputs.values(), *window.speed_inputs.values(),
                *window.xy_scan_boxes.values(), window.scan_interval, window.scan_settle, window.scan_output):
        box.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
    for group in control_panel.findChildren(QGroupBox):
        group.layout().setContentsMargins(9, 8, 9, 7)
        group.layout().setSpacing(5)
    control_scroll.setFixedWidth(296)
    control_scroll.setWidget(control_panel)
    assemble_window(window, control_scroll)


def build_camera(window):
    window.video_label = QLabel("等待相机图像")
    window.video_label.setAlignment(Qt.AlignCenter)
    window.video_label.setStyleSheet("background: #15191e; color: #d8dee7;")
    window.video_label.setMinimumSize(400, 140)
    # 忽略上一张图片的尺寸建议，缩放窗口时图像区域才不会越撑越大。
    window.video_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
    window.video_label.setMouseTracking(True)
    window.roi_band = QRubberBand(QRubberBand.Rectangle, window.video_label)

    window.status_label = QLabel("控制：正在初始化")
    window.camera_status_label = QLabel("相机：启动中")
    window.info_label = QLabel("相机信息：等待数据")
    window.focus_label = QLabel("等待数据")
    window.focus_label.setAlignment(Qt.AlignCenter)
    window.focus_label.setFixedWidth(82)
    window.focus_label.setStyleSheet("font-weight:bold; color:#91efdc;")
    window.control_label = QLabel("XY：等待连接\nZ：等待连接")
    window.details = QWidget()
    status_layout = QVBoxLayout(window.details)
    status_layout.setContentsMargins(10, 2, 10, 4)
    status_layout.setSpacing(2)
    for label in (window.status_label, window.camera_status_label, window.info_label, window.control_label):
        label.setWordWrap(True)
        label.setTextFormat(Qt.PlainText)
    status_layout.addWidget(window.control_label)
    status_layout.addWidget(window.info_label)
    window.details.hide()

    # 左侧上下箭头、中间可逐位编辑的毫秒数、右侧自动曝光勾选框。
    window.exposure_box = QDoubleSpinBox()
    window.exposure_box.setObjectName("exposureBox")
    window.exposure_box.setDecimals(3)  # 1 微秒 = 0.001 毫秒
    window.exposure_box.setRange(0, 0)
    window.exposure_box.setSpecialValueText("等待相机")
    window.exposure_box.setSuffix(" ms")
    window.exposure_box.setSingleStep(1.0)
    window.exposure_box.setAccelerated(True)
    window.exposure_box.setKeyboardTracking(False)  # 输入途中不提交，也不改变光标位置
    window.exposure_box.setAlignment(Qt.AlignCenter)
    window.exposure_box.setMinimumWidth(148)
    window.exposure_box.setMinimumHeight(34)
    window.exposure_box.setEnabled(False)
    window.exposure_box.setToolTip("单击调整 1 ms，长按加速；直接编辑后按回车或移开焦点应用")
    window.exposure_box.setStyleSheet("""
        QDoubleSpinBox#exposureBox { padding-left: 32px; padding-right: 5px; font-size: 16px; }
        QDoubleSpinBox#exposureBox:disabled { color: #586270; background: #f2f4f7; }
        QDoubleSpinBox#exposureBox::up-button {
            subcontrol-origin: border; subcontrol-position: top left; width: 28px;
        }
        QDoubleSpinBox#exposureBox::down-button {
            subcontrol-origin: border; subcontrol-position: bottom left; width: 28px;
        }
    """)
    window.auto_exposure = QCheckBox("自动曝光")
    window.auto_exposure.setChecked(True)
    window.auto_exposure.setEnabled(False)
    window.auto_exposure.toggled.connect(window.change_exposure)
    window.exposure_box.valueChanged.connect(window.change_exposure)
    camera_group = QGroupBox("相机")
    camera_layout = QGridLayout(camera_group)
    camera_layout.addWidget(window.exposure_box, 0, 0)
    camera_layout.addWidget(window.auto_exposure, 0, 1)

    window.gain_box = QSpinBox()
    window.gain_box.setSuffix(" %")
    window.gain_box.setRange(0, 0)
    window.gain_box.setSpecialValueText("等待相机")
    window.gain_box.setKeyboardTracking(False)
    window.gain_box.setEnabled(False)
    window.gain_box.setToolTip("相机增益百分数，以设备范围和回读为准；关闭自动曝光后可设置")
    window.gain_box.valueChanged.connect(window.change_gain)
    window.camera_diagnostic = QLabel("相机诊断：等待设备；新帧时序未验证")
    window.camera_diagnostic.setTextFormat(Qt.PlainText)
    window.camera_diagnostic.setWordWrap(True)
    camera_layout.addWidget(window.gain_box, 1, 0)
    camera_layout.addWidget(QLabel("增益"), 1, 1)
    status_layout.addWidget(window.camera_diagnostic)

    capture_group = QGroupBox("图像采集")
    capture_grid = QGridLayout(capture_group)
    window.btn_save = QPushButton("保存一张")
    window.btn_record_start = QPushButton("开始录像")
    window.btn_record_stop = QPushButton("停止录像")
    window.btn_auto = QPushButton("自动截图")
    for index, (button, command) in enumerate((
        (window.btn_save, "save"), (window.btn_record_start, "record_start"),
        (window.btn_auto, "auto"), (window.btn_record_stop, "record_stop"),
    )):
        button.clicked.connect(lambda checked=False, c=command: window.send_text(c))
        capture_grid.addWidget(button, index // 2, index % 2)
    return camera_group, capture_group


def build_xy_controls(window, controls, xy_backend):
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
        button.pressed.connect(lambda d=(dx, dy), b=button: window.start_jog("XY", d, b))
        button.released.connect(window.end_jog)
        arrows.addWidget(button, row, column)
        window.motion_buttons.append((button, "XY"))
    xy_center = QLabel("XY")
    xy_center.setAlignment(Qt.AlignCenter)
    arrows.addWidget(xy_center, 1, 1)
    xy_layout.addLayout(arrows)
    speed_group = QGroupBox("XY 速度  /  mm/s" + ("  ·  最高 8" if xy_backend == "g474" else ""))
    speeds = QVBoxLayout(speed_group)
    window.speed_readback = QLabel("实读 · 等待设备")
    window.speed_readback.setTextFormat(Qt.PlainText)
    window.speed_readback.setWordWrap(True)
    window.speed_readback.setVisible(xy_backend == "g474")
    speeds.addWidget(window.speed_readback)
    speed_grid = QGridLayout()
    for row, axis in enumerate(("X", "Y")):
        speed = QDoubleSpinBox()
        speed.setDecimals(5)
        speed.setRange(0.00001, 100.0)
        speed.setSingleStep(0.1)
        if xy_backend == "g474":
            speed.setValue(XY_DEFAULT_SPEED_MM_S)
        speed.setToolTip("点击 Set 应用输入值。设备实际速度见状态区的 S 实读。")
        window.speed_inputs[axis] = speed
        set_button = QPushButton("Set")
        window.speed_buttons[axis] = set_button
        set_button.setAccessibleName(f"设置 {axis} 速度")
        set_button.clicked.connect(
            lambda checked=False, a=axis:
            window.set_axis_speed(a)
        )
        speed_grid.addWidget(QLabel(axis), row, 0)
        speed_grid.addWidget(speed, row, 1)
        speed_grid.addWidget(set_button, row, 2)
    speeds.addLayout(speed_grid)
    window.btn_xy_defaults = QPushButton("应用默认 · 5 mm/s / 100 ms")
    window.btn_xy_defaults.setVisible(xy_backend == "g474")
    window.btn_xy_defaults.setToolTip("设置并核对 X、Y 两轴的速度和加减速时间")
    window.btn_xy_defaults.clicked.connect(lambda: window.manual_command("xy_defaults", "XY"))
    speeds.addWidget(window.btn_xy_defaults)
    distance_grid = QGridLayout()
    for row, axis in enumerate(("X", "Y")):
        amount = QDoubleSpinBox()
        amount.setDecimals(4)
        amount.setRange(0.0001, MAX_XY_MOVE_MM)
        amount.setSingleStep(0.1)
        amount.setValue(0.1)
        amount.setAlignment(Qt.AlignCenter)
        amount.setSuffix(" mm")
        window.axis_inputs[axis] = amount
        distance_grid.addWidget(amount, row, 1)
        for column, direction in enumerate((-1, 1), start=1):
            sign = "−" if direction < 0 else "+"
            button = QPushButton(f"{axis}{sign} 单次")
            button.setAccessibleName(f"{axis}{sign} 单次")
            button.setToolTip(f"{axis}{sign} 单次移动")
            button.clicked.connect(
                lambda checked=False, a=axis, d=direction:
                window.move_once(a, d)
            )
            distance_grid.addWidget(button, row, 0 if direction < 0 else 2)
            window.motion_buttons.append((button, axis))
    xy_layout.addLayout(distance_grid)
    window.btn_xy_check = QPushButton("重新核对 / 重连 XY")
    window.btn_xy_check.clicked.connect(lambda: window.manual_command("xy_check", "XY"))
    speeds.addWidget(window.btn_xy_check)
    controls.addWidget(xy_group)
    window.btn_position = QPushButton("刷新 XY 状态与位置" if xy_backend == "g474" else "刷新 XY 位置")
    window.btn_position.clicked.connect(lambda: window.manual_command("position"))
    window.motion_buttons.append((window.btn_position, "X"))
    speeds.addWidget(window.btn_position)
    distance_grid.setColumnStretch(1, 1)
    speed_grid.setColumnStretch(1, 1)
    window.xy_group = xy_group
    return speed_group


def build_field(window, controls):
    # 两种取点共用手动 XY 和相机。标定有效区与评分 ROI 独立。
    window.field_group = QGroupBox("XY 范围与视野")
    fg = QGridLayout(window.field_group)
    window.area_mode = QComboBox()
    window.area_mode.addItems(["手填扫描范围", "中心准星 · 取样品四角", "标定视野 · 同一特征"])
    window.area_mode.setParent(window.field_group)
    window.area_mode.hide()  # 标定、取角和手填由导航切换，保留原范围状态和校验入口。
    window.field_mag = QLineEdit()
    window.field_mag.setPlaceholderText("当前倍率 / 光路标识")
    window.field_mag.setMaxLength(64)
    fg.addWidget(window.field_mag, 1, 0, 1, 2)
    window.btn_field_box = QPushButton("框选有效区")
    window.btn_field_box.setCheckable(True)
    window.btn_field_box.toggled.connect(window.on_field_box)
    window.btn_field_save = QPushButton("保存标定…")
    window.btn_field_save.clicked.connect(window.save_field)
    fg.addWidget(window.btn_field_box, 2, 0)
    fg.addWidget(window.btn_field_save, 2, 1)
    window.point_buttons = []
    for i in range(5):
        button = QPushButton()
        button.clicked.connect(lambda checked=False, slot=i: window.record_xy_point(slot))
        fg.addWidget(button, 3+i//2, i%2)
        window.point_buttons.append(button)
    window.btn_points_clear = QPushButton("清空取点")
    window.btn_points_clear.clicked.connect(window.clear_points)
    fg.addWidget(window.btn_points_clear, 5, 1)
    window.field_message = QLabel()
    window.field_message.setTextFormat(Qt.PlainText)
    window.field_message.setWordWrap(True)
    fg.addWidget(window.field_message, 6, 0, 1, 2)
    window.btn_field_load = QPushButton("载入标定…")
    window.btn_field_load.clicked.connect(window.load_field)
    window.btn_field_remove = QPushButton("手填步长")
    window.btn_field_remove.clicked.connect(window.remove_field)
    fg.addWidget(window.btn_field_load, 7, 0)
    fg.addWidget(window.btn_field_remove, 7, 1)
    window.field_info = QLabel()
    window.field_info.setWordWrap(True)
    window.field_info.setTextFormat(Qt.PlainText)
    fg.addWidget(window.field_info, 8, 0, 1, 2)
    window.field_confirm = QCheckBox("确认倍率、相机和安装方向")
    fg.addWidget(window.field_confirm, 9, 0, 1, 2)
    window.overlap = QDoubleSpinBox()
    window.overlap.setRange(0, 99.99)
    window.overlap.setValue(50)
    window.overlap.setPrefix("目标重叠  ")
    window.overlap.setSuffix(" %")
    fg.addWidget(window.overlap, 10, 0, 1, 2)
    window.overlap_slider = QSlider(Qt.Horizontal)
    window.overlap_slider.setRange(0, 9999)
    window.overlap_slider.setSingleStep(100)
    window.overlap_slider.setPageStep(500)
    window.overlap_slider.setValue(5000)
    window.overlap_slider.setAccessibleName("目标重叠率")
    window.overlap_slider.valueChanged.connect(lambda value: window.overlap.setValue(value/100))
    window.overlap.valueChanged.connect(lambda value: window.overlap_slider.setValue(round(value*100)))
    fg.addWidget(window.overlap_slider, 11, 0, 1, 2)
    controls.addWidget(window.field_group)


def build_z_controls(window, controls, z_backend):
    # Z 保留原来的步数和短段长按，不换算成毫米。
    z_group = QGroupBox("Z 轴  /  G474" if z_backend == "g474" else "Z 轴  /  Arduino")
    z_grid = QGridLayout(z_group)
    amount = QSpinBox()
    amount.setRange(1, MAX_Z_MOVE_STEPS)
    amount.setValue(200)
    amount.setSuffix(" 步")
    window.axis_inputs["Z"] = amount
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
            window.move_once("Z", d)
        )
        hold_button = QPushButton(f"长按 Z{sign}")
        hold_button.setAutoRepeat(False)
        hold_button.setToolTip("松开或移出按钮请求全局停止" if z_backend == "g474"
                               else "松开或移出按钮停止；Z 需走完当前最多 50 步")
        hold_button.pressed.connect(lambda d=direction, b=hold_button: window.start_jog("Z", d, b))
        hold_button.released.connect(window.end_jog)
        z_grid.addWidget(step_button, 0, column * 2)
        z_hold.addWidget(hold_button)
        window.motion_buttons.extend(((step_button, "Z"), (hold_button, "Z")))
    controls.addWidget(z_group)
    window.reference_group = QGroupBox("软件参考与 A / B")
    z_grid = QGridLayout(window.reference_group)
    window.z_reference_buttons = []
    for column, (text, reset) in enumerate((("确认软件参考", False), ("当前位置设零", True))):
        if z_backend == "g474":
            text = "建立零参考" if not reset else "重设零参考"
        button = QPushButton(text)
        button.setToolTip("人工核对 Z 接线和当前位置后点击；G474 从此处累计为 0，清除旧 A/B；不发脉冲，不是机械回零"
                         if z_backend == "g474" else "仅建立新软件参考并清除 A/B，不发送运动，也不是机械回零")
        button.clicked.connect(lambda checked=False, zero=reset:
                               window.manual_command("reference", "Z", zero))
        z_grid.addWidget(button, 3, column)
        window.z_reference_buttons.append(button)
    window.z_reference_label = QLabel("指令累计：等待连接\n软件参考：未确认\nA：未记录\nB：未记录")
    window.z_reference_label.setWordWrap(False)
    window.z_reference_label.setFixedHeight(window.z_reference_label.fontMetrics().lineSpacing() * 4 + 6)
    window.z_reference_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
    z_grid.addWidget(window.z_reference_label, 4, 0, 1, 2)
    window.z_mark_buttons, window.z_return_buttons = {}, {}
    for column, mark in enumerate(("A", "B")):
        button = QPushButton("记录 " + mark)
        button.clicked.connect(lambda checked=False, m=mark:
                               window.manual_command("mark", "Z", m))
        z_grid.addWidget(button, 5, column)
        window.z_mark_buttons[mark] = button
        button = QPushButton("返回 " + mark)
        button.setToolTip("明确点击后，移动到当前软件参考的指令位置；不补偿反向间隙")
        button.clicked.connect(lambda checked=False, m=mark: window.return_z_mark(m))
        z_grid.addWidget(button, 6, column)
        window.z_return_buttons[mark] = button
    window.btn_z_invalidate = QPushButton("手动移轴 / 失步后使参考失效")
    window.btn_z_invalidate.clicked.connect(lambda:
        window.manual_command("invalidate", "Z", "操作者报告位置或脉冲配置改变"))
    z_grid.addWidget(window.btn_z_invalidate, 7, 0, 1, 2)
    controls.addWidget(window.reference_group)

    scan_group = QGroupBox("Z 定点扫描")
    scan_grid = QGridLayout(scan_group)
    window.scan_a, window.scan_b = QSpinBox(), QSpinBox()
    for box, prefix in ((window.scan_a, "A  "), (window.scan_b, "B  ")):
        box.setRange(-2147483647, 2147483647)
        box.setPrefix(prefix)
        box.setKeyboardTracking(False)
        box.valueChanged.connect(window.update_scan_plan)
    scan_grid.addWidget(window.scan_a, 0, 0)
    scan_grid.addWidget(window.scan_b, 0, 1)
    window.scan_interval = QSpinBox()
    window.scan_interval.setRange(1, MAX_Z_MOVE_STEPS)
    window.scan_interval.setValue(8)
    window.scan_interval.setSuffix(" 脉冲")
    window.scan_interval.valueChanged.connect(window.update_scan_plan)
    window.scan_settle = QSpinBox()
    window.scan_settle.setRange(0, 60000)
    window.scan_settle.setValue(200)
    window.scan_settle.setSuffix(" ms")
    window.scan_settle.setToolTip("初始试验等待值，需要实机比较；不代表已测得停稳")
    scan_grid.addWidget(QLabel("采样间隔"), 1, 0)
    scan_grid.addWidget(window.scan_interval, 1, 1)
    scan_grid.addWidget(QLabel("停稳等待"), 2, 0)
    scan_grid.addWidget(window.scan_settle, 2, 1)
    window.sample_name = QLineEdit()
    window.sample_name.setPlaceholderText("样品 / 视野名称")
    window.sample_name.setToolTip("用于扫描记录和原图文件名前缀；留空则使用默认编号")
    output_group = QGroupBox("样品与保存目录")
    output_grid = QGridLayout(output_group)
    output_grid.addWidget(window.sample_name, 0, 0, 1, 2)
    window.scan_output = QLineEdit(str(SAVE_DIR))
    window.scan_output.setToolTip("扫描数据目录；每条曲线使用唯一 Run，不覆盖旧数据")
    window.btn_scan_output = QPushButton("目录…")
    window.btn_scan_output.clicked.connect(window.choose_scan_output)
    output_grid.addWidget(window.scan_output, 1, 0)
    output_grid.addWidget(window.btn_scan_output, 1, 1)
    window.btn_roi = QPushButton("框选 ROI")
    window.btn_roi.setCheckable(True)
    window.btn_roi.toggled.connect(window.on_roi_mode)
    window.btn_full_roi = QPushButton("使用全图")
    window.btn_full_roi.clicked.connect(window.use_full_roi)
    window.roi_label = QLabel("ROI：全图")
    window.roi_label.setTextFormat(Qt.PlainText)
    window.roi_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    window.show_roi = QCheckBox("显示边框")
    window.show_roi.setChecked(True)
    window.show_roi.setToolTip("只隐藏黄色轮廓。扫描仍使用所选区域评分，并保存整幅原图。")
    window.show_roi.toggled.connect(window.refresh_roi)
    window.roi_bar = QWidget()
    roi_layout = QHBoxLayout(window.roi_bar)
    roi_layout.setContentsMargins(12, 4, 12, 4)
    roi_layout.addWidget(QLabel("清晰度评分"))
    roi_layout.addWidget(window.roi_label, 1)
    for widget in (window.btn_roi, window.btn_full_roi, window.show_roi):
        roi_layout.addWidget(widget)
    window.roi_bar.hide()
    window.scan_plan_label = QLabel("等待相机和 A/B")
    window.scan_plan_label.setWordWrap(True)
    window.scan_plan_label.setTextFormat(Qt.PlainText)
    window.scan_plan_label.setFixedHeight(window.scan_plan_label.fontMetrics().lineSpacing() * 4 + 6)
    window.fine_source_widget = QWidget()
    fine_layout = QHBoxLayout(window.fine_source_widget)
    fine_layout.setContentsMargins(0, 0, 0, 0)
    window.fine_source_label = QLabel()
    window.fine_source_label.setTextFormat(Qt.PlainText)
    window.fine_source_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
    window.btn_clear_fine = QPushButton("独立扫描")
    window.btn_clear_fine.setToolTip("清除精扫来源，保留当前输入的参数")
    window.btn_clear_fine.clicked.connect(window.clear_fine_source)
    fine_layout.addWidget(window.fine_source_label, stretch=1)
    fine_layout.addWidget(window.btn_clear_fine)
    window.fine_source_widget.hide()
    scan_grid.addWidget(window.fine_source_widget, 7, 0, 1, 2)
    scan_grid.addWidget(window.scan_plan_label, 8, 0, 1, 2)
    window.btn_scan = QPushButton("开始 Z 扫描")
    window.btn_scan.clicked.connect(window.start_scan)
    window.scan_status = QLabel("扫描：空闲")
    window.scan_status.setWordWrap(True)
    window.scan_status.setTextFormat(Qt.PlainText)
    window.btn_history = QPushButton("历史记录")
    window.btn_history.clicked.connect(window.open_history)
    window.scan_inputs = [window.scan_a, window.scan_b, window.scan_interval, window.scan_settle,
        window.sample_name, window.scan_output, window.btn_scan_output, window.btn_roi,
        window.btn_full_roi, window.btn_clear_fine]
    controls.addWidget(output_group)
    controls.addWidget(scan_group)
    scan_grid.setColumnStretch(0, 1)
    scan_grid.setColumnStretch(1, 1)
    output_grid.setColumnStretch(0, 1)
    window.z_group = z_group
    window.output_group, window.scan_group = output_group, scan_group


def build_xy_scan(window, controls):
    xy_scan_group = QGroupBox("固定 Z · XY 蛇形采集")
    xy_scan_grid = QGridLayout(xy_scan_group)
    window.xy_scan_boxes = {}
    window.xy_input_labels = {}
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
        box.valueChanged.connect(window.clear_xy_preview)
        window.xy_scan_boxes[key] = box
        window.xy_input_labels[key] = QLabel(title)
        xy_scan_grid.addWidget(window.xy_input_labels[key], row, 0)
        xy_scan_grid.addWidget(box, row, 1)
    window.xy_scan_boxes["xy_tolerance_mm"].setToolTip("需按实机回读表现设置；0 表示严格相等，不是已标定精度")
    window.xy_settle = QSpinBox()
    window.xy_settle.setRange(0, 60000)
    window.xy_settle.setValue(200)
    window.xy_settle.setSuffix(" ms")
    window.xy_settle.valueChanged.connect(window.clear_xy_preview)
    xy_scan_grid.addWidget(QLabel("停稳等待"), 7, 0)
    xy_scan_grid.addWidget(window.xy_settle, 7, 1)
    window.btn_xy_best = QPushButton("选峰值")
    window.btn_xy_best.setToolTip("只选中有效最高分点，也可手动选其他点")
    window.btn_xy_best.clicked.connect(window.select_best_z)
    window.btn_xy_focus = QPushButton("确认用于 XY")
    window.btn_xy_focus.clicked.connect(window.confirm_fixed_z)
    window.focus_group = QGroupBox("XY 采集高度 · Z 指令脉冲")
    focus_grid = QGridLayout(window.focus_group)
    window.xy_focus_label = QLabel()
    window.xy_focus_label.setWordWrap(True)
    window.xy_focus_label.setTextFormat(Qt.PlainText)
    window.btn_to_z = QPushButton("去 Z 扫描选点")
    window.btn_to_z.clicked.connect(lambda: window.switch_page("z", "focus"))
    window.btn_current_z = QPushButton("使用当前 Z")
    window.btn_current_z.setToolTip("记录当前已确认的指令累计，不发运动，无需 A/B")
    window.btn_current_z.clicked.connect(window.use_current_z)
    window.z_input = QLineEdit()
    window.z_input.setPlaceholderText("有符号整数脉冲")
    window.z_input.setMaxLength(20)
    window.z_input.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
    window.btn_input_z = QPushButton("移动到此高度")
    window.btn_input_z.clicked.connect(lambda: window.return_selected_point(entered=True))
    window.btn_accept_z = QPushButton("已核对画面，确认用于 XY")
    window.btn_accept_z.clicked.connect(window.confirm_fixed_z)
    focus_grid.addWidget(window.btn_current_z, 0, 0)
    focus_grid.addWidget(window.btn_to_z, 0, 1)
    focus_grid.addWidget(window.z_input, 1, 0)
    focus_grid.addWidget(window.btn_input_z, 1, 1)
    focus_grid.addWidget(window.xy_focus_label, 2, 0, 1, 2)
    focus_grid.addWidget(window.btn_accept_z, 3, 0, 1, 2)
    focus_grid.setColumnStretch(0, 1)
    focus_grid.setColumnStretch(1, 1)
    window.btn_range_mode = QPushButton("手填扫描范围")
    window.btn_range_mode.clicked.connect(window.toggle_range_mode)
    controls.insertWidget(3, window.btn_range_mode)
    controls.insertWidget(4, window.focus_group)
    window.btn_xy_preview = QPushButton("刷新路线与磁盘")
    window.btn_xy_preview.clicked.connect(window.preview_xy_route)
    window.btn_xy_results = QPushButton("采集结果")
    window.btn_xy_results.clicked.connect(window.toggle_xy_results)
    window.first_confirm = QCheckBox("已核对到首点全程及容差")
    window.first_confirm.setToolTip("已检查从当前位置到首点的全部分段路径及本轮位置容差")
    window.first_confirm.toggled.connect(window.update_xy_controls)
    window.btn_xy_first = QPushButton("前往首点")
    window.btn_xy_first.clicked.connect(window.start_xy_first)
    window.xy_range_confirm = QCheckBox("已确认区域、路径和本轮容差")
    window.xy_range_confirm.setToolTip("矩形内及到首点路径须可用；容差和停稳是试采设置，待实测")
    window.xy_range_confirm.toggled.connect(window.update_xy_controls)
    window.btn_xy_scan = QPushButton("开始 XY 蛇形采集")
    window.btn_xy_scan.clicked.connect(window.start_xy_scan)
    window.route_estimate = QLabel()
    window.route_estimate.setWordWrap(True)
    window.route_estimate.setTextFormat(Qt.PlainText)
    window.route_estimate.setStyleSheet("color:#006b61;")
    xy_scan_grid.addWidget(window.route_estimate, 9, 0, 1, 2)
    window.disk_label = QLabel()
    window.disk_label.setWordWrap(True)
    window.disk_label.setTextFormat(Qt.PlainText)
    window.disk_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    window.path_label = QLabel()
    window.path_label.setWordWrap(True)
    window.path_label.setTextFormat(Qt.PlainText)
    controls.addWidget(xy_scan_group)

    xy_scan_grid.setColumnStretch(1, 1)
    window.xy_scan_group = xy_scan_group


def assemble_window(window, control_scroll):
    offline = window.offline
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
    window.pages = {}
    for key, text in (("manual", "手动定位"), ("z", "Z 扫描"), ("xy", "XY 采集"), ("cal", "视野标定")):
        if key == "cal":
            top.addStretch()
            window.roi_menu = QPushButton("ROI · 全图")
            window.roi_menu.setCheckable(True)
            window.roi_menu.setMinimumWidth(116)
            window.roi_menu.toggled.connect(window.roi_bar.setVisible)
            window.roi_menu.toggled.connect(lambda visible: window.btn_roi.setChecked(False) if not visible else None)
            top.addWidget(window.roi_menu)
        button = QPushButton(text)
        button.setCheckable(True)
        button.setProperty("tab", key != "cal")
        button.clicked.connect(lambda checked, k=key: window.switch_page(k))
        window.pages[key] = button
        top.addWidget(button)
    top.addWidget(window.btn_history)
    top.addWidget(window.btn_stop)
    layout.addWidget(header)
    if window.runtime:
        window.session_bar = SessionBar(window)
        layout.addWidget(window.session_bar)
    layout.addWidget(window.roi_bar)

    body = QHBoxLayout()
    body.setSpacing(0)
    sidebar = QVBoxLayout()
    sidebar.setSpacing(0)
    sidebar.addWidget(control_scroll, 1)
    # 小屏幕只滚动设置项，启动与路径确认始终在视野内。
    window.launch = QWidget()
    launch = QVBoxLayout(window.launch)
    launch.setContentsMargins(10, 5, 10, 8)
    launch.addWidget(window.btn_scan)
    refresh = QHBoxLayout()
    refresh.addWidget(window.btn_xy_preview)
    refresh.addWidget(window.btn_xy_results)
    launch.addLayout(refresh)
    launch.addWidget(window.disk_label)
    launch.addWidget(window.path_label)
    first_row = QHBoxLayout()
    first_row.addWidget(window.first_confirm)
    first_row.addWidget(window.btn_xy_first)
    launch.addLayout(first_row)
    launch.addWidget(window.xy_range_confirm)
    launch.addWidget(window.btn_xy_scan)
    window.pause_bar = QWidget()
    pause_buttons = QHBoxLayout(window.pause_bar)
    pause_buttons.setContentsMargins(0, 0, 0, 0)
    window.btn_pause = QPushButton("暂停")
    window.btn_resume = QPushButton("继续")
    window.btn_pause.setToolTip("本点完成后暂停，继续前会重新核对位置和采集条件")
    window.btn_pause.clicked.connect(window.pause_scan)
    window.btn_resume.clicked.connect(window.resume_scan)
    pause_buttons.addWidget(window.btn_pause)
    pause_buttons.addWidget(window.btn_resume)
    window.pause_bar.hide()
    sidebar.addWidget(window.launch)
    sidebar.addWidget(window.pause_bar)
    body.addLayout(sidebar)
    right = QVBoxLayout()
    right.setSpacing(0)
    body.addLayout(right, 1)
    layout.addLayout(body, 1)
    window.monitor = QWidget()
    window.monitor.setObjectName("monitor")
    preview = QVBoxLayout(window.monitor)
    preview.setContentsMargins(0, 0, 0, 0)
    preview.setSpacing(0)
    bar = QHBoxLayout()
    bar.setSpacing(10)
    bar.setContentsMargins(12, 4, 8, 4)
    window.live_caption = QLabel("实时预览")
    bar.addWidget(window.live_caption)
    window.camera_status_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    window.camera_status_label.setMaximumHeight(42)
    bar.addWidget(window.camera_status_label, 1)
    bar.addWidget(QLabel("Laplacian"))
    bar.addWidget(window.focus_label)
    window.btn_compare = QPushButton("局部对照")
    window.btn_compare.setCheckable(True)
    window.btn_compare.setChecked(True)
    window.btn_picture = QPushButton("放大画面")
    window.btn_picture.setCheckable(True)
    window.btn_footprint = QPushButton("有效画幅")
    window.btn_footprint.setCheckable(True)
    window.btn_footprint.setToolTip("青框为已确认的标定有效区，黄色 ROI 另行控制")
    window.btn_footprint.toggled.connect(window.refresh_roi)
    for button in (window.btn_footprint, window.btn_compare, window.btn_picture):
        bar.addWidget(button)
    preview.addLayout(bar)
    pictures = QHBoxLayout()
    pictures.setSpacing(0)
    pictures.addWidget(window.video_label, 4)
    window.compare = QWidget()
    window.compare.setMinimumWidth(164)
    window.compare.setMaximumWidth(320)
    comparison = QVBoxLayout(window.compare)
    comparison.setContentsMargins(8, 4, 8, 8)
    window.live_crop, window.saved_crop = QLabel(), QLabel()
    window.live_z, window.saved_z = QLabel("当前画面"), QLabel("选点 · 静态")
    for caption, image in ((window.live_z, window.live_crop), (window.saved_z, window.saved_crop)):
        image.setAlignment(Qt.AlignCenter)
        image.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        image.setWordWrap(True)
        image.setTextFormat(Qt.PlainText)
        image.setStyleSheet("background:#202d35; color:#c8dadd;")
        caption.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        comparison.addWidget(caption)
        comparison.addWidget(image, 1)
    pictures.addWidget(window.compare, 1)
    preview.addLayout(pictures, 1)

    window.scan_panel = ScanPanel()
    panel = window.scan_panel
    panel.layout_box.setCurrentIndex(1)
    panel.btn_history.hide()
    panel.selection_changed.connect(window.update_record_actions)
    panel.selection_changed.connect(window.update_xy_controls)
    panel.selection_changed.connect(window.update_comparison)
    panel.btn_revisit.setText("移动到此高度")
    panel.btn_revisit.clicked.connect(lambda: window.return_selected_point())
    panel.btn_fine_scan.clicked.connect(window.prepare_fine_scan)
    panel.actions.insertWidget(0, window.btn_xy_best)
    panel.actions.insertWidget(2, window.btn_xy_focus)
    panel.btn_expand.toggled.connect(window.show_workspace)
    window.btn_compare.toggled.connect(window.show_workspace)
    window.btn_picture.toggled.connect(window.show_workspace)
    window.image_splitter = QSplitter(Qt.Vertical)
    window.image_splitter.setChildrenCollapsible(False)
    window.image_splitter.addWidget(window.monitor)
    window.image_splitter.addWidget(panel)
    window.image_splitter.setSizes([430, 310])
    panel.setMinimumHeight(304)
    window.image_splitter.setHandleWidth(5)
    right.addWidget(window.image_splitter, 1)
    right.addWidget(window.details)

    footer = QWidget()
    footer.setStyleSheet("QWidget#foot { background:#f3f7fa; border-top:1px solid #dce4ea; }")
    footer.setObjectName("foot")
    bottom = QHBoxLayout(footer)
    bottom.setContentsMargins(9, 4, 10, 4)
    window.btn_details = QPushButton("设备状态")
    window.btn_details.setCheckable(True)
    window.btn_details.toggled.connect(window.details.setVisible)
    window.coordinates = QLabel("XY 未读取　 Z 未确认")
    window.coordinates.setMinimumWidth(256)
    window.coordinates.setToolTip("XY 为最近一次双轴回读，Z 为指令累计，非实测位置")
    bottom.addWidget(window.btn_details)
    bottom.addWidget(window.coordinates)
    messages = QVBoxLayout()
    messages.setSpacing(1)
    for label in (window.status_label, window.scan_status):
        label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        messages.addWidget(label)
    window.scan_status.setStyleSheet("color:#036c63;")
    bottom.addLayout(messages, 1)
    bottom.addWidget(window.btn_quit)
    layout.addWidget(footer)
    window.setCentralWidget(central)
    if offline:
        for widget in (window.roi_menu, window.pages["manual"], window.pages["cal"], window.pages["xy"],
                       window.btn_stop, window.btn_details, window.coordinates, control_scroll):
            widget.hide()
        panel.btn_gallery.setChecked(True)
