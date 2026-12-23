# Control.py
# 一个工作线程管理 XYZ；G474 共用一条串口，兼容直连 ASI 与旧 UNO。
# XY 使用 mm，Z 使用整数脉冲，不做两轴/三轴同步插补。

import math
import queue
import threading
import time
import uuid

import serial
import ASI
import G474
from ASI import (XY_UNITS_PER_MM, MAX_XY_MOVE_MM, XY_MOVE_TIMEOUT, XY_MAX_TIMEOUT, JOG_MAX_SECONDS, xy_units)
from G474 import parse_xy_reply
from PyQt5.QtCore import QThread, pyqtSignal


BAUDRATE = 115200
Z_CHUNK_STEPS = 50      # 固件不能中途停止，因此每次只发送 50 步
MAX_Z_MOVE_STEPS = 10000
Z_PULSES_PER_REV = 3200  # 用户已确认的驱动器档位
Z_LEAD_MM = 4.0         # 1204、1:1 传动下的理论换算，不是位移标定
JOG_MAX_XY_MM = 5.0     # XY 长按一次只发一条 R，各参与轴最多走 5 mm
JOG_MAX_Z_STEPS = 2000
JOG_HEARTBEAT_TIMEOUT = 0.4  # GUI 卡住时，XY 发 HALT，Z 不再发送下一段
XY_READBACK_ATTEMPTS = 3     # 包含首次查询，只用于手动运动结束后的明确忙回复。
XY_READBACK_INTERVAL_S = 0.020

Z_REFERENCE_FIELDS = ("connection_id", "z_reference_id", "view_context_id",
                      "pulses_per_rev", "lead_mm", "gear_ratio", "full_steps_per_rev")


def check_z_target(position, target=None, reference=None):
    """只检查快照，不操作设备；历史定位还必须属于同一次参考和视野。"""
    if not position.get("z_position_valid") or not position.get("z_reference_confirmed"):
        raise ValueError("Z 参考无效或尚未确认，不能自动定位")
    if reference is not None:
        for key in Z_REFERENCE_FIELDS:
            value = reference.get(key)
            if ((key in Z_REFERENCE_FIELDS[:3] and (not isinstance(value, str) or not value))
                    or (key in Z_REFERENCE_FIELDS[3:] and (type(value) not in (int, float) or not math.isfinite(value) or value <= 0))
                    or value != position.get(key)):
                raise ValueError("连接、Z 参考、视野或脉冲比例已改变，历史数据只能查看")
    if target is None:
        return
    if type(target) is not int or type(position.get("z_command_steps")) is not int:
        raise ValueError("Z 位置必须是整数脉冲")
    allowed = position.get("allowed_z_range")
    if allowed is None:
        raise ValueError("请先手动记录 A/B，建立允许自动移动的范围")
    low, high = allowed
    if not low <= position["z_command_steps"] <= high or not low <= target <= high:
        raise ValueError("当前位置或目标超出已确认的 A/B 范围")
    if abs(target - position["z_command_steps"]) > MAX_Z_MOVE_STEPS:
        raise ValueError("Z 定位跨度超过 10000 脉冲，未发送运动")


class ControlThread(QThread):
    text_ready = pyqtSignal(str)
    info_ready = pyqtSignal(str)
    busy_changed = pyqtSignal(bool)
    connection_ready = pyqtSignal(bool, bool)
    speed_ready = pyqtSignal(str, float)
    position_ready = pyqtSignal(object)
    result_ready = pyqtSignal(object)

    def __init__(self, xy_port="", z_port="", xy_backend="asi", z_backend="uno"):
        super().__init__()
        if xy_backend not in ("asi", "g474"):
            raise ValueError("未知的 XY 连接方式")
        if z_backend not in ("none", "uno", "g474") or (z_backend == "g474" and xy_backend != "g474"):
            raise ValueError("G474 Z 必须与 G474 XY 共用连接")
        if z_backend == "g474" and z_port.strip() and z_port.strip().upper() != xy_port.strip().upper():
            raise ValueError("G474 Z 不另选串口，请使用同一个 G474 端口")
        self.xy_backend = xy_backend
        self.z_backend = z_backend
        self.xy_driver = {"asi": ASI, "g474": G474}[xy_backend]
        self.xy_session = None
        self.xy_sequence = 0
        self.xy_rx = bytearray()
        self.xy_discard = False
        self.xy_tx_uncertain = False
        self.xy_checked = False
        self.xy_protocol_ready = False
        self.xy_motion_locked = False
        self.xy_ready = False
        self.xy_position_mm = None
        self.xy_read_time = None
        self.xy_motion_result = {}
        self.xy_connection_id = uuid.uuid4().hex
        self.xy_coordinate_id = uuid.uuid4().hex  # 同一坐标系可跨视野，失联后不能恢复旧取点。
        self.xy_port = xy_port.strip().upper()
        self.z_port = self.xy_port if z_backend == "g474" else (z_port.strip().upper() if z_backend == "uno" else "")
        self.xy_ser = None
        self.z_ser = None
        self.xy_speed = {}
        self.xy_profile = None
        self.xy_profile_supported = None
        self.xy_can_correct_low_speed = False
        self.xy_position = "未读取"
        self.z_steps = 0    # 本次连接后已收到 Finish 的指令累计，不是编码器位置
        self.z_motion_index = 0  # 移走又移回同一读数，也需要重新确认焦面。
        self.z_position_known = z_backend != "g474"
        self.z_supported = False
        self.z_probe_done = False
        self.z_hardware_confirmed = False  # 仅指操作者明确确认，不是电气/机械反馈。
        self.z_state = "UNKNOWN"
        self.z_capabilities = {}
        self.z_report = {}
        self.z_motion_result = {}
        self.z_keep_id = None
        self.z_keep_sent = 0.0
        self.last_keep_interval_ms = None
        self.runtime = None
        self.g474_last_reply_id = None
        self.connection_id = uuid.uuid4().hex
        self.z_reference_id = None
        self.z_reference_confirmed = False
        self.z_marks = {}
        self.allowed_z_range = None
        self.control_owner = "manual"
        self.view_context_id = uuid.uuid4().hex
        self.request_context = {}
        self.rejected_request = None

        self.running = True
        self.busy = True    # 串口初始化完成前不接收运动
        self.commands = queue.Queue(maxsize=1)
        self.command_lock = threading.RLock()
        self.cancel_motion = threading.Event()
        self.jogging = False
        self.jog_alive = 0.0
        self.jog_started = 0.0

    def send_command(self, command, axis="", value=0, owner="manual", request_id=None, reference=None):
        """GUI 只放入一条任务；运动期间不积压点击，也不在这里读写串口。"""
        def reject(reason):
            if request_id is not None:
                self.rejected_request = (request_id, reason)
            if self.runtime:
                self.runtime.control_event(self, "control_rejected", command=command, axis=axis,
                    task_id=owner, reason=reason, request_id=request_id, fault=True)
            self.text_ready.emit(reason)
            return False

        with self.command_lock:
            if self.runtime and self.runtime.moving and command != "xy_stop":
                return reject("会话迁移期间不接受新控制任务")
            if not self.running or self.busy:
                return reject("控制器忙，请等待完成或先停止当前运动" if self.running else "控制线程已退出")
            if command != "snapshot" and owner != self.control_owner:
                return reject("运动控制权由其他任务持有，请先停止该任务")
            if owner != "manual" and self.cancel_motion.is_set() and command != "snapshot":
                return reject("当前任务已取消，不能继续发送运动")
            if command == "jog" and axis == "XY":
                if (not isinstance(value, tuple) or len(value) != 2
                        or any(v not in (-1, 0, 1) for v in value) or value == (0, 0)):
                    return False
            elif command == "speed":
                limit = G474.XY_MAX_SPEED_MM_S if self.xy_backend == "g474" else 100
                if (axis not in ("X", "Y") or type(value) not in (int, float)
                        or not math.isfinite(value) or not 0.00001 <= value <= limit):
                    return reject(f"速度设置超出 0.00001–{limit:g} mm/s，未下发")
            elif command == "xy_defaults":
                if axis != "XY" or self.xy_backend != "g474":
                    return False
            elif command in ("move", "jog"):
                if axis not in ("X", "Y", "Z") or not math.isfinite(value):
                    return False
                limit = MAX_Z_MOVE_STEPS if axis == "Z" else MAX_XY_MOVE_MM
                if command == "move" and (value == 0 or abs(value) > limit):
                    return False
                if axis == "Z" and value != int(value):
                    return False
                if command == "jog" and value not in (-1, 1):
                    return False
            elif command == "z_to":
                if axis != "Z" or type(value) is not int or (reference is not None and not isinstance(reference, dict)):
                    return False
            elif command == "xy_to":
                if axis != "XY" or not isinstance(value, dict):
                    return False
                try:
                    for key in ("x_mm", "y_mm"):
                        xy_units(value[key])
                except (ValueError, KeyError, TypeError):
                    return False
            elif command in ("reference", "mark"):
                if (axis != "Z" or (command == "mark" and value not in ("A", "B"))
                        or (command == "reference" and type(value) is not bool)):
                    return False
            elif command not in ("position", "snapshot", "invalidate", "xy_check", "xy_stop"):
                return False

            port = self.z_ser if axis == "Z" else self.xy_ser
            if command not in ("position", "snapshot", "invalidate", "xy_check") and (port is None or not port.is_open):
                return reject("对应设备未连接，请在启动时选择正确串口")
            if self.xy_backend == "g474":
                if command in ("speed", "xy_defaults") and not self.xy_can_configure():
                    return reject("XY 参数设置不可用，请核对连接和固件状态")
                if command in ("move", "jog", "xy_to") and axis in ("X", "Y", "XY"):
                    axes = ("".join(a for a, d in zip("XY", value) if d)
                            if command == "jog" and axis == "XY" else axis)
                    problem = self.xy_move_problem(axes)
                    if problem:
                        return reject(problem)
            if (self.z_backend == "g474" and axis == "Z" and command in ("move", "jog", "z_to")
                    and not self.position_snapshot()["z_motion_ready"]):
                state = self.position_snapshot()
                missing = [name for name, ok in (
                    ("Z 扩展", self.z_supported), ("XY 就绪", self.xy_ready),
                    ("未锁定", not self.xy_motion_locked), ("Z 空闲", self.z_state == "IDLE"),
                    ("Z 参考", state["z_reference_confirmed"]), ("Z 位置", state["z_position_valid"]),
                    ("Z 保活", self.z_keep_id)) if not ok]
                return reject("请先核对 G474/ASI，并明确确认 Z 接线和建立零参考，未通过：" + "、".join(missing))
            if self.control_owner == "manual":
                self.cancel_motion.clear()
            self.jog_alive = time.monotonic()
            self.busy = True
            self.request_context = {"request_id": request_id or uuid.uuid4().hex, "owner": owner}
            if command == "z_to" and reference is not None:
                self.request_context["reference"] = {key: reference.get(key) for key in Z_REFERENCE_FIELDS}
            self.commands.put_nowait((command, axis, value))
            if self.runtime and command != "snapshot":
                self.runtime.log("control_request", task_id=owner, request_id=self.request_context["request_id"],
                                 command=command, axis=axis, value=value)
        self.busy_changed.emit(True)
        return True

    def acquire_control(self, owner):
        """锁住整个任务；停稳、拍照、写盘期间也不允许手动插入运动。"""
        with self.command_lock:
            if self.runtime and self.runtime.moving:
                return False
            if not owner or owner == "manual" or not self.running or self.busy or self.control_owner != "manual":
                return False
            self.control_owner = owner
            self.cancel_motion.clear()
            self.position_ready.emit(self.position_snapshot())
            return True

    def release_control(self, owner):
        with self.command_lock:
            if self.busy or self.control_owner != owner:
                return False
            self.control_owner = "manual"
            self.position_ready.emit(self.position_snapshot())
            return True

    def request_z_move(self, target_steps, request_id, owner, reference=None):
        return self.send_command("z_to", "Z", target_steps, owner, request_id, reference)

    def request_xy_move(self, x_mm, y_mm, request_id, owner, reference=None):
        return self.send_command("xy_to", "XY", {"x_mm": x_mm, "y_mm": y_mm,
            "expected_start": reference.get("xy_position_mm") if reference else None,
            "xy_coordinate_id": reference.get("xy_coordinate_id") if reference else None,
            "xy_connection_id": reference.get("xy_connection_id") if reference else None}, owner, request_id)

    def request_position(self, request_id):
        return self.send_command("snapshot", request_id=request_id)

    def position_snapshot(self):
        """只描述已确认指令，不把累计步数包装成编码器位置。"""
        with self.command_lock:
            return {
                "connection_id": self.connection_id,
                "z_reference_id": self.z_reference_id,
                "z_command_steps": self.z_steps,
                "z_motion_index": self.z_motion_index,
                "z_position_valid": self.z_position_known and self.z_ser is not None and self.z_ser.is_open,
                "z_reference_confirmed": self.z_reference_confirmed,
                "motion_busy": self.busy, "control_owner": self.control_owner,
                "marks": dict(self.z_marks), "allowed_z_range": self.allowed_z_range,
                "pulses_per_rev": Z_PULSES_PER_REV, "lead_mm": Z_LEAD_MM,
                "full_steps_per_rev": 200, "gear_ratio": 1,
                "scale_calibrated": False,
                "position_source": "g474_complete_pulse_count" if self.z_backend == "g474" else "acknowledged_command_steps",
                "view_context_id": self.view_context_id,
                "state_monotonic_ns": time.monotonic_ns(),
                "xy_backend": self.xy_backend, "xy_connection_id": self.xy_connection_id,
                "xy_coordinate_id": self.xy_coordinate_id,
                "xy_session": self.xy_session, "xy_ready": self.xy_ready,
                "xy_motion_locked": self.xy_motion_locked,
                "xy_can_query": bool(self.xy_ser is not None and self.xy_ser.is_open and self.xy_protocol_ready),
                "xy_position_mm": dict(self.xy_position_mm) if self.xy_position_mm is not None else None,
                "xy_read_time": self.xy_read_time,
                "xy_source": self.xy_driver.POSITION_SOURCE,
                "xy_speed_mm_s": dict(self.xy_speed),
                "xy_profile": dict(self.xy_profile) if self.xy_profile is not None else None,
                "xy_profile_supported": self.xy_profile_supported,
                "xy_can_configure": self.xy_can_configure(),
                "z_backend": self.z_backend, "z_supported": self.z_supported,
                "z_operator_confirmed": self.z_hardware_confirmed,
                "z_controller_state": self.z_state,
                "z_controller_report": dict(self.z_report),
                "z_motion_ready": (self.z_ser is not None if self.z_backend != "g474" else
                    bool(self.z_ser is not None and self.z_supported and self.z_keep_id
                         and self.z_reference_confirmed and self.z_position_known and self.xy_ready
                         and not self.xy_motion_locked and self.z_state == "IDLE")),
                "z_can_reference": (self.z_position_known if self.z_backend != "g474" else
                    bool(self.z_ser is not None and self.z_supported and self.xy_ready
                         and not self.xy_motion_locked and self.z_state == "IDLE")),
            }

    def invalidate_z_reference(self, reason):
        if self.runtime:
            self.runtime.control_event(self, "z_reference_invalidated", reason=reason, fault=True)
        self.z_keep_id = None
        self.z_hardware_confirmed = False
        self.z_reference_id = None
        self.z_reference_confirmed = False
        self.z_marks.clear()
        self.allowed_z_range = None
        self.text_ready.emit(f"Z 参考已失效：{reason}")

    def stop_motion(self):
        # 不排在普通任务后面，运动等待循环也能立即看到这个标志。
        self.cancel_motion.set()
        # 空闲/故障时的 Esc 也要送到 MCU；串口写入仍只在 run 中执行。
        with self.command_lock:
            if self.xy_driver.STOP_WHEN_IDLE and self.running and not self.busy and self.xy_ser is not None:
                self.busy = True
                self.request_context = {"request_id": uuid.uuid4().hex, "owner": self.control_owner}
                self.commands.put_nowait(("xy_stop", "XY", 0))
                self.busy_changed.emit(True)

    def stop_thread(self):
        self.running = False
        self.stop_motion()

    def should_stop(self):
        if not self.running or self.cancel_motion.is_set():
            return True
        if self.jogging:
            now = time.monotonic()
            if now - self.jog_alive > JOG_HEARTBEAT_TIMEOUT:
                self.cancel_motion.set()
                self.text_ready.emit("长按已停止：按钮松开或界面未继续响应")
                return True
            if now - self.jog_started >= JOG_MAX_SECONDS:
                self.cancel_motion.set()
                self.text_ready.emit("达到单次长按时间上限，请松开后重新按")
                return True
        return False

    def read_reply(self, port, timeout=1.0):
        return ASI.read_reply(port, timeout)

    def send_xy(self, command):
        return ASI.send(self, command)

    def invalidate_xy(self, reason):
        self.xy_coordinate_id = uuid.uuid4().hex
        self.xy_ready = self.xy_checked = False
        self.xy_can_correct_low_speed = False
        self.xy_position_mm = None
        self.xy_read_time = None
        self.xy_position = "位置未确认"
        self.view_context_id = uuid.uuid4().hex
        self.text_ready.emit("XY 未就绪：" + reason)

    def xy_can_configure(self):
        return bool(self.xy_ser is not None and self.xy_ser.is_open and self.xy_protocol_ready
                    and (self.xy_checked or self.xy_can_correct_low_speed)
                    and not self.xy_motion_locked and not self.xy_tx_uncertain
                    and self.xy_profile_supported is not False)

    def update_xy_ready(self):
        self.xy_ready = (self.xy_checked and not self.xy_motion_locked and self.xy_position_mm is not None
                         and (self.xy_backend != "g474" or not G474.profile_problem(self)))

    def xy_move_problem(self, axes):
        if self.xy_motion_locked:
            return "XY 固件运动已锁定，可查询和停止"
        problem = G474.profile_problem(self)
        if problem:
            return problem
        if not self.xy_ready or self.xy_tx_uncertain:
            return "XY 尚未核对或结果未知，请先停止并重新核对连接"
        disabled = [axis for axis in axes if not self.xy_profile[f"RS_{axis}"] & 0x02]
        if disabled:
            return "ASI " + "、".join(disabled) + " 轴未使能（AXIS_DISABLED）"
        return ""

    def read_g474(self, timeout):
        return G474.read_reply(self, timeout)

    def write_g474(self, verb, fields=""):
        return G474.write(self, verb, fields)

    def poll_xy_events(self):
        return self.xy_driver.poll_events(self)

    def g474_request(self, verb, fields="", timeout=4, interruptible=True):
        return G474.request(self, verb, fields, timeout, interruptible)

    def g474_check(self):
        return G474.check(self)

    def read_xy_position(self, after_stop=False):
        connection = (self.xy_session, self.xy_connection_id)
        positions = self.xy_driver.read_position(self, after_stop)
        if connection != (self.xy_session, self.xy_connection_id):
            raise RuntimeError("读取 XY 坐标期间会话或连接改变")
        self.remember_xy_position(positions)
        self.update_xy_ready()
        return positions

    def read_manual_xy_position(self, *, until_release=False):
        """手动运动终态后的只读复核。自然结束期间若松键，交回驱动处理本次停止。"""
        proof = self.xy_motion_result
        connection = (proof.get("motion_session"), proof.get("motion_connection_id"))
        for attempt in range(1, XY_READBACK_ATTEMPTS + 1):
            if connection != (self.xy_session, self.xy_connection_id):
                raise RuntimeError("运动后 XY 会话或连接改变，无法确认坐标")
            if until_release and self.cancel_motion.is_set():
                return None
            if not self.running:
                raise InterruptedError("控制器正在关闭，已结束 XY 坐标回读")
            try:
                return self.read_xy_position(after_stop=True)
            except (ASI.PositionBusyError, G474.FirmwareError) as error:
                if isinstance(error, G474.FirmwareError) and error.code != "BUSY":
                    raise
                self.xy_position_mm = self.xy_read_time = None
                self.xy_ready = False
                self.xy_position = "等待 ASI 空闲后回读"
                if until_release and self.cancel_motion.is_set():
                    return None
                if attempt == XY_READBACK_ATTEMPTS or not self.running:
                    raise
                if until_release:
                    self.cancel_motion.wait(XY_READBACK_INTERVAL_S)
                else:
                    time.sleep(XY_READBACK_INTERVAL_S)

    def remember_xy_position(self, positions):
        self.xy_position_mm = positions
        self.xy_read_time = time.monotonic_ns()
        self.xy_position = f"X {positions['x_mm']:.4f} mm，Y {positions['y_mm']:.4f} mm"

    def g474_move(self, verb, fields, timeout):
        return G474.move(self, verb, fields, timeout)

    def move_xy_to(self, target):
        if (target.get("xy_connection_id") is not None
                and target["xy_connection_id"] != self.xy_connection_id):
            raise ValueError("XY 连接已改变，请重新预览路线")
        if not self.xy_ready:
            raise ValueError("XY 尚未核对位置")
        current = self.read_xy_position(after_stop=self.xy_backend == "g474")
        if self.should_stop():
            return False  # 出发位置回读期间按 Esc，尚未发送 M/MOVE_ABS。
        if (target.get("xy_coordinate_id") not in (None, self.xy_coordinate_id)
                or (target.get("expected_start") is not None and current != target["expected_start"])):
            self.invalidate_xy("出发坐标与已核对的位置不符")
            raise ValueError("XY 起点改变，未发送运动，请重新核对坐标和路径")
        distances = [(axis, target[axis.lower() + "_mm"] - current[axis.lower() + "_mm"]) for axis in ("X", "Y")]
        if any(abs(distance) > MAX_XY_MOVE_MM + 1e-9 for _, distance in distances):
            raise ValueError("XY 每轴单段不能超过 10 mm")
        timeout = self.xy_timeout(distances)
        return self.xy_driver.move_absolute(self, target, timeout)

    def open_serials(self):
        if self.xy_port and self.xy_port == self.z_port and self.z_backend != "g474":
            self.text_ready.emit("XY 和 Z 不能选择同一串口，本次不连接运动设备")
            return
        if self.xy_port and self.running:
            try:
                self.xy_ser = serial.Serial(self.xy_port, BAUDRATE, timeout=0.05, write_timeout=0.5)
                self.cancel_motion.wait(0.3)
                self.xy_ser.reset_input_buffer()
                self.xy_driver.check(self)
                if self.xy_driver.CONNECTION_MESSAGE:
                    self.text_ready.emit(self.xy_driver.CONNECTION_MESSAGE.format(port=self.xy_port))
            except Exception as e:
                self.invalidate_xy(str(e))
                # v1 保留串口用于 STOP 和重新核对；不支持的旧固件也不试探运动。
                if not self.xy_driver.KEEP_PORT_ON_CHECK_ERROR:
                    if self.xy_ser is not None:
                        self.xy_ser.close()
                    self.xy_ser = None
                self.text_ready.emit(f"XY 连接失败：{e}")

        if self.z_backend == "g474":
            # XY 核对失败也保留本地 Z 只读诊断；不能据此开放 Z 运动。
            if self.xy_ser is not None and self.xy_protocol_ready and not self.z_probe_done:
                try:
                    G474.check_z(self)
                except Exception as error:
                    G474.lose_z_reference(self, str(error))
                    self.text_ready.emit("G474 Z 核对失败：" + str(error))
            return
        if self.z_backend == "uno" and self.z_port and self.running:
            try:
                self.z_ser = serial.Serial(self.z_port, BAUDRATE, timeout=0.05, write_timeout=0.5)
                reply = self.read_reply(self.z_ser, timeout=4.0)
                if reply != "Ready":
                    raise RuntimeError(f"未收到 test.ino 的 Ready：{reply}")
                self.connection_id = uuid.uuid4().hex
                self.z_steps = 0
                self.z_position_known = True
                self.invalidate_z_reference("新连接，请确认当前软件参考")
                self.text_ready.emit(f"Arduino Z 已连接：{self.z_port}，约 1000 步/秒")
            except Exception as e:
                if self.z_ser is not None:
                    self.z_ser.close()
                self.z_ser = None
                self.text_ready.emit(f"Z 连接失败：{e}")

    def check_direct_xy(self):
        return ASI.check(self)

    def show_control_info(self, read_position=False):
        if self.xy_ser is not None and read_position:
            self.read_xy_position()
        xy = "XY：未连接"
        if self.xy_ser is not None:
            digits = 6 if self.xy_profile is not None else 5
            speed = " / ".join(f"{axis} {self.xy_speed[axis]:.{digits}f}" if axis in self.xy_speed else f"{axis} 未知"
                               for axis in ("X", "Y"))
            xy = f"XY [{self.xy_backend} · {self.xy_port}]：{self.xy_position} | S 实读 {speed} mm/s"
            if self.xy_backend == "g474":
                if self.xy_profile is None:
                    xy += "\nAC / RS：未确认"
                else:
                    state = self.xy_profile
                    enabled = " / ".join(f"{axis} {'使能' if state[f'RS_{axis}'] & 0x02 else '失能'} (RS={state[f'RS_{axis}']})"
                                         for axis in ("X", "Y"))
                    xy += f"\nAC 实读 X {state['AC_X_MS']} / Y {state['AC_Y_MS']} ms | {enabled}"
                problem = G474.profile_problem(self)
                if problem:
                    xy += f" | {problem}"
            if self.xy_motion_locked:
                xy += " | 只读：固件锁运动（MOTION=LOCKED），可查询和停止"
        z = "Z：未连接"
        if self.z_backend == "g474":
            total = f"{self.z_steps:+d}" if self.z_position_known else "未知"
            confirmed = "操作者参考已确认" if self.z_reference_confirmed else "接线/零参考待人工确认"
            capability = "固件功能可用" if self.z_supported else "未检测到可用的 Z 扩展"
            z = f"Z [G474 · 共用 {self.xy_port}]：{capability} | {confirmed} | 完整脉冲累计 {total}（非实测位置）"
        elif self.z_ser is not None:
            z = f"Z [{self.z_port}]：本次指令累计 {self.z_steps:+d} 步（非实测位置）| 脉冲期间约 1000 步/s"
        elif not self.z_position_known:
            z = "Z：连接已关闭，最后一段是否完成未知，请检查设备"
        self.info_ready.emit(xy + "\n" + z)
        self.connection_ready.emit(self.xy_ser is not None and self.xy_ready,
                                   self.z_ser is not None and self.z_ser.is_open)
        self.position_ready.emit(self.position_snapshot())

    def halt_xy(self):
        return self.xy_driver.stop(self)

    def move_xy(self, axis, distance_mm):
        return self.xy_driver.move_relative(self, axis, distance_mm)

    def xy_timeout(self, distances):
        return ASI.motion_timeout(self, distances)

    def move_z_to(self, target_steps, reference=None):
        """Python 指令绝对定位；UNO 仍只接收方向和相对脉冲数。"""
        if type(target_steps) is not int:
            raise ValueError("Z 目标必须是整数脉冲")
        check_z_target(self.position_snapshot(), target_steps, reference)
        delta = target_steps - self.z_steps
        if self.should_stop():
            return False
        if delta == 0:
            return True
        return self.move_motor(1 if delta > 0 else -1, abs(delta))

    def move_motor(self, direction, steps):
        """Arduino Z：分短段发送，严格等 Finish，避免松开后还执行一大串步数。"""
        if direction not in (-1, 1) or type(steps) is not int or not 0 < steps <= MAX_Z_MOVE_STEPS:
            raise ValueError("Z 方向或脉冲数无效")
        if self.z_backend == "g474":
            return G474.move_z(self, direction * steps)
        remaining = steps
        deadline = time.monotonic() + 2 + steps / 1000 + math.ceil(steps / Z_CHUNK_STEPS)
        while remaining > 0:
            if self.should_stop():
                return False
            count = min(remaining, Z_CHUNK_STEPS)
            # test.ino: 500 us 高 + 500 us 低，约 1000 脉冲/s。
            # 当前 3200 脉冲/转，若 4 mm 导程且 1:1 传动，理论约 1.25 mm/s。
            # 每段约 50 ms；等待回复产生的间隙会让实际平均速度略低。
            self.z_position_known = False
            # 只允许上一回复剩下的换行符；额外 Finish/Ready 不能预确认下一段。
            self.check_z_input()
            if time.monotonic() >= deadline:
                raise TimeoutError("Z 逻辑移动总等待超时")
            self.z_ser.write(f"{direction} {count}\n".encode("ascii"))
            reply = self.read_reply(self.z_ser, timeout=min(1.0, max(0.01, deadline - time.monotonic())))
            if reply != "Finish":
                raise RuntimeError(f"Arduino 未确认运动完成：{reply}")
            self.z_steps += direction * count
            self.check_z_input()
            self.z_position_known = True
            remaining -= count
        return not self.should_stop()

    def check_z_input(self):
        """只消耗已确认回复后的 CR/LF；额外消息意味着请求对应关系失效。"""
        waiting = getattr(self.z_ser, "in_waiting", 0)
        if waiting and self.z_ser.read(waiting).strip(b"\r\n"):
            self.z_position_known = False
            self.invalidate_z_reference("Arduino 出现未对应请求的额外回复")
            raise RuntimeError("Arduino 回复失序，不再发送后续脉冲")

    def run(self):
        try:
            self.open_serials()
            self.show_control_info()
            if not self.xy_port and not self.z_port:
                self.text_ready.emit("仅相机预览；运动设备未连接")
            with self.command_lock:
                self.busy = False
            self.busy_changed.emit(False)

            while self.running:
                try:
                    command, axis, value = self.commands.get(timeout=0.02 if self.z_backend == "g474" else 0.05)
                except queue.Empty:
                    if self.xy_ser is not None:
                        try:
                            self.poll_xy_events()
                        except Exception as error:
                            self.invalidate_xy(str(error))
                            G474.lose_z_reference(self, str(error))
                            if isinstance(error, serial.SerialException):
                                if self.z_ser is self.xy_ser:
                                    self.z_ser = None
                                self.xy_ser.close()
                                self.xy_ser = None
                            self.show_control_info()
                    if self.z_ser is not None and self.z_backend == "uno":
                        try:
                            self.check_z_input()
                        except Exception as error:
                            self.z_position_known = False
                            self.invalidate_z_reference(str(error))
                            self.z_ser.close()
                            self.z_ser = None
                            self.show_control_info()
                    continue
                context = dict(self.request_context)
                before_z = self.z_steps
                self.xy_motion_result = {"motion_connection_id": self.xy_connection_id,
                    "motion_session": self.xy_session, "motion_was_ready": self.xy_ready,
                    "motion_write_started": False}
                self.z_motion_result = {}
                result = {**context, "command": command, "axis": axis,
                          "target_steps": value if command == "z_to" else None,
                          "status": "cancelled", "error": None}
                try:
                    if self.should_stop() and command not in ("xy_stop", "xy_check", "snapshot", "position"):
                        if command in ("move", "jog", "xy_to"):
                            self.text_ready.emit("已取消，本次未发送运动")
                        continue
                    if command == "position":
                        axis = "X"
                        previous = self.xy_position_mm
                        if self.xy_backend == "g474":
                            G474.refresh_position(self)
                        else:
                            self.show_control_info(read_position=True)
                        if previous is not None and previous != self.xy_position_mm:
                            # 没有派发运动，坐标却自行变化，可能在上位机以外移轴或改了零点。
                            self.xy_coordinate_id = uuid.uuid4().hex
                            self.view_context_id = uuid.uuid4().hex
                            self.text_ready.emit("检测到外部 XY 变化，请重新取点并确认视野")
                        if self.xy_backend == "g474":
                            result["position_request_id"] = self.g474_last_reply_id
                    elif command == "snapshot":
                        axis = "XY"  # 以下若失败，撤销 XY 就绪，不影响 UNO 参考。
                        self.poll_xy_events()
                        if self.z_backend == "g474" and self.z_supported:
                            G474.read_z(self)
                    elif command == "xy_check":
                        if self.xy_ser is None or not self.xy_ser.is_open:
                            if not self.xy_port or (self.xy_port == self.z_port and self.z_backend != "g474"):
                                raise ValueError("请先选择独立的 XY 串口")
                            self.xy_ser = serial.Serial(self.xy_port, BAUDRATE, timeout=0.05, write_timeout=0.5)
                        self.xy_driver.reconnect(self)
                    elif command == "xy_stop":
                        self.halt_xy()
                        if self.xy_backend == "g474":
                            self.text_ready.emit("已收到本次全局停止的空闲确认")
                    elif command == "xy_defaults":
                        state = G474.apply_defaults(self)
                        self.text_ready.emit(f"默认参数已应用并回读确认 · S 实读 X {state['VX_MM_S']:.6f} / "
                                             f"Y {state['VY_MM_S']:.6f} mm/s，AC 各 100 ms")
                    elif command == "invalidate":
                        self.invalidate_z_reference(str(value))
                        self.z_position_known = False
                    elif command == "reference":
                        if self.z_backend == "g474":
                            G474.reference_z(self)
                            self.text_ready.emit("已按人工确认建立 G474 零参考，未发送运动；请重新记录 A/B")
                        elif not self.z_position_known:
                            raise ValueError("Z 累计已不可信，请检查设备并重新连接")
                        elif value:  # 显式“当前位置设为零”，只修改软件参考
                            self.z_steps = 0
                        if self.z_backend != "g474":
                            self.z_reference_id = uuid.uuid4().hex
                            self.z_reference_confirmed = True
                            self.z_marks.clear()
                            self.allowed_z_range = None
                            self.text_ready.emit("已建立新的 Z 软件参考，未发送运动；请重新记录 A/B")
                    elif command == "mark":
                        if not self.z_position_known or not self.z_reference_confirmed:
                            raise ValueError("请先确认当前 Z 软件参考")
                        marks = {**self.z_marks, value: self.z_steps}
                        if len(marks) == 2 and abs(marks["B"] - marks["A"]) > MAX_Z_MOVE_STEPS:
                            raise ValueError("A/B 跨度不能超过 10000 脉冲")
                        self.z_marks = marks
                        if len(marks) == 2:
                            self.allowed_z_range = (min(marks.values()), max(marks.values()))
                        self.text_ready.emit(f"已记录 {value}：{self.z_steps:+d} 脉冲")
                    elif command == "z_to":
                        completed = self.move_z_to(value, context.get("reference"))
                        result["status"] = "completed" if completed else "cancelled"
                        self.text_ready.emit("Z 目标指令已完成" if completed else "Z 定位已取消")
                    elif command == "xy_to":
                        result["target_xy_mm"] = {key: value[key] for key in ("x_mm", "y_mm")}
                        completed = self.move_xy_to(value)
                        result["status"] = "completed" if completed else "cancelled"
                    elif command == "speed":
                        speed = self.xy_driver.set_speed(self, axis, value)
                        if not math.isfinite(speed) or speed <= 0:
                            raise RuntimeError(f"无法确认 {axis} 速度")
                        self.xy_speed[axis] = speed
                        self.speed_ready.emit(axis, speed)
                        digits = 6 if self.xy_backend == "g474" else 5
                        self.text_ready.emit(f"{axis} 速度已设为 {speed:.{digits}f} mm/s")
                    elif command == "move":
                        self.text_ready.emit(f"{axis} 开始移动：{value:+g} {'步' if axis == 'Z' else 'mm'}")
                        if axis == "Z":
                            completed = self.move_motor(1 if value > 0 else -1, abs(int(value)))
                        else:
                            completed = self.move_xy(axis, value)
                        if axis == "Z":
                            self.text_ready.emit(f"{axis} 移动完成" if completed else f"{axis} 运动已停止")
                        result["status"] = "completed" if completed else "cancelled"
                    elif command == "jog":
                        self.jogging = True
                        self.jog_started = time.monotonic()
                        self.text_ready.emit(f"{axis} 长按移动，松开停止")
                        message = f"{axis} 长按运动已停止"
                        if axis != "Z":
                            # ASI Console 同样使用按下 R、松开 HALT。
                            # 保留有限终点，串口断开后也不会留下无限速度运动。
                            distance = (tuple(v * JOG_MAX_XY_MM for v in value) if axis == "XY"
                                        else value * JOG_MAX_XY_MM)
                            completed = self.move_xy(axis, distance)
                        else:
                            total = 0
                            while not self.should_stop():
                                if total >= JOG_MAX_Z_STEPS:
                                    message = "达到单次长按距离/步数上限，请松开后重新按"
                                    break
                                chunk = JOG_MAX_Z_STEPS if self.z_backend == "g474" else Z_CHUNK_STEPS
                                count = min(chunk, JOG_MAX_Z_STEPS - total)
                                if not self.move_motor(value, count):
                                    break
                                total += count
                            self.text_ready.emit(message)
                            completed = not self.should_stop() and self.xy_motion_result.get("wire_status") != "CANCELLED"
                        result["status"] = "completed" if completed else "cancelled"
                    if command not in ("move", "jog", "z_to", "xy_to"):
                        result["status"] = "completed"
                    if axis in ("X", "Y", "XY") and command in ("move", "jog"):
                        self.xy_driver.finish_manual(self, context, result)
                        if result["status"] == "completed":
                            self.text_ready.emit(f"{axis} 移动完成并已回读" if command == "move"
                                                 else "已到达本次长按的距离上限，请松开后重新按")
                        elif self.xy_motion_result.get("REASON") == "JOG_LIMIT":
                            self.text_ready.emit("达到长按时间上限，控制器已停止")
                        elif self.xy_motion_result.get("REASON") == "KEEP_TIMEOUT":
                            self.text_ready.emit("长按续报中断，控制器已停止，请重新核对")
                        elif self.xy_motion_result.get("cancelled_before_motion_write"):
                            self.text_ready.emit("已取消，本次未发送运动")
                        else:
                            self.text_ready.emit(f"{axis} 运动已取消")
                except Exception as e:
                    # 超时后不重试运动：无法判断前一条是否已经执行，必须重新连接。
                    config_error = (self.xy_backend == "g474" and command in ("speed", "xy_defaults", "position")
                                    and self.xy_protocol_ready and not self.xy_tx_uncertain
                                    and not isinstance(e, serial.SerialException)
                                    and getattr(e, "code", None) != "STOP_UNCONFIRMED"
                                    and (not self.cancel_motion.is_set() or self.xy_motion_result.get("stop_confirmed")))
                    if config_error:
                        self.xy_ready = False
                        if command in ("speed", "xy_defaults"):
                            self.xy_position_mm = self.xy_read_time = None
                            self.xy_position = "请刷新位置"
                    known_error = (self.xy_motion_result.get("xy_failure_confirmed")
                                   and isinstance(e, G474.FirmwareError))
                    if not isinstance(e, ValueError) and axis in ("X", "Y", "XY") and not (config_error or known_error):
                        self.invalidate_xy(str(e))
                        G474.lose_z_reference(self, str(e))
                        if self.xy_ser is not None and self.xy_driver.close_on_error(self, e):
                            if self.z_ser is self.xy_ser:
                                self.z_ser = None
                            self.xy_ser.close()
                            self.xy_ser = None
                    if axis == "Z" and self.z_backend == "g474" and not isinstance(e, ValueError):
                        G474.lose_z_reference(self, str(e))
                        self.invalidate_xy("共用控制器的 Z 请求失败，须显式重新核对")
                        if self.xy_ser is not None and G474.close_on_error(self, e):
                            self.xy_ser.close()
                            self.xy_ser = self.z_ser = None
                    elif axis == "Z" and self.z_backend == "uno" and self.z_ser is not None and (not isinstance(e, ValueError) or not self.z_position_known):
                        self.z_ser.close()
                        self.z_ser = None
                        self.z_position_known = False
                        self.invalidate_z_reference(str(e))
                    result["status"], result["error"] = "error", str(e)
                    self.text_ready.emit(f"控制请求失败：{e}")
                finally:
                    self.jogging = False
                    with self.command_lock:
                        if axis == "Z" and self.z_steps != before_z:
                            self.z_motion_index += 1
                        self.busy = False
                    self.show_control_info()
                    result["position"] = self.position_snapshot()
                    if axis in ("X", "Y", "XY"):
                        result.update(self.xy_motion_result)
                        result.setdefault("xy_readback_mm", result["position"]["xy_position_mm"])
                    elif axis == "Z":
                        result.update(self.z_motion_result)
                    result["finished_monotonic_ns"] = time.monotonic_ns()
                    self.result_ready.emit(result)
                    self.busy_changed.emit(False)
        finally:
            self.running = False
            for port in {id(p): p for p in (self.xy_ser, self.z_ser) if p is not None}.values():
                if port is not None:
                    port.close()
            self.xy_ser = None
            self.xy_ready = False
            self.xy_position_mm = None
            self.z_ser = None
            self.z_position_known = False
            self.invalidate_z_reference("控制连接已关闭")
            with self.command_lock:
                self.busy = False
            if not self.commands.empty():
                command, axis, value = self.commands.get_nowait()
                self.result_ready.emit({**self.request_context, "command": command, "axis": axis,
                    "target_steps": value if command == "z_to" else None, "status": "cancelled",
                    "error": None, "position": self.position_snapshot(),
                    "finished_monotonic_ns": time.monotonic_ns()})
            self.position_ready.emit(self.position_snapshot())
            self.busy_changed.emit(False)
            self.connection_ready.emit(False, False)
            self.text_ready.emit("控制线程已退出")
