# PC 直连 ASI：串口收发、单位/速度检查和有限运动；只由 Control 工作线程调用。
import math
import re
import time
import uuid
from decimal import Decimal

XY_UNITS_PER_MM = 10000
MAX_XY_MOVE_MM = 10.0
XY_MOVE_TIMEOUT = 10.0
XY_MAX_TIMEOUT = 600.0
JOG_MAX_SECONDS = 5.0
MOTION_REQUIRES_READY = False  # 直连保留既有手动入口检查方式
STOP_WHEN_IDLE = False
KEEP_PORT_ON_CHECK_ERROR = False
CONNECTION_MESSAGE = None
POSITION_SOURCE = "direct_asi_readback"


class PositionBusyError(RuntimeError):
    """读坐标前的 STATUS 明确返回了 B。"""


def xy_units(value):
    """整数 ASI 单位用于规划，避免步长累加后浮点漂移。"""
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("XY 坐标须为有限数值")
    units = Decimal(str(value)) * XY_UNITS_PER_MM
    if units != units.to_integral_value() or not -2147483648 <= units <= 2147483647:
        raise ValueError("XY 坐标最多四位小数，且须在 ASI 整数范围内")
    return int(units)


def read_reply(port, timeout=1.0):
    """等待完整的一行；兼容 CR/LF，串口短超时不会把半行当成回复。"""
    data = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        char = port.read(1)
        if char in (b"\r", b"\n"):
            if data:
                return data.decode("ascii", errors="replace").strip()
        elif char:
            data.extend(char)
            if len(data) > 256:
                raise RuntimeError("串口回复过长，协议可能不匹配")
    raise TimeoutError("等待设备完整回复超时")

def send(control, command):
    """只用于 ASI：命令以回车结尾；不要用它给 Arduino 发步数。"""
    control.xy_ser.write((command + "\r").encode("ascii"))
    return control.read_reply(control.xy_ser)

def check(control):
    # 直连兼容入口：仍只读型号、单位与速度。
    reply = control.send_xy("N")
    if "MS2000" not in reply.upper().replace("-", ""):
        raise RuntimeError(f"未识别为 ASI MS-2000：{reply}")
    for axis in ("X", "Y"):
        # 查询而不修改单位和速度。旧固件 UM 回复可能没有 :A 前缀。
        reply = control.send_xy(f"UM {axis}?")
        match = re.search(rf"\b{axis}\s*=\s*([-+\d.eE]+)", reply)
        if not match or float(match[1]) != XY_UNITS_PER_MM:
            raise RuntimeError(f"{axis} 单位不是预期的 10000 units/mm：{reply}")
        reply = control.send_xy(f"S {axis}?")
        match = re.search(rf"\b{axis}\s*=\s*([-+\d.eE]+)", reply)
        speed = float(match[1]) if match else 0
        if not math.isfinite(speed) or speed <= 0:
            raise RuntimeError(f"无法读取 {axis} 速度：{reply}")
        control.xy_speed[axis] = speed
        control.speed_ready.emit(axis, speed)
    control.text_ready.emit(f"ASI XY 已连接：{control.xy_port}，沿用控制器当前速度")
    control.xy_checked = control.xy_ready = True
    control.xy_protocol_ready = True
    control.xy_motion_locked = False

def reconnect(control):
    control.xy_connection_id = uuid.uuid4().hex
    control.view_context_id = uuid.uuid4().hex
    check(control)
    control.read_xy_position()


def read_position(control, after_stop=False):
    status = control.send_xy("/")
    if status == "B":
        raise PositionBusyError("ASI 尚未空闲，不能读取成对坐标")
    if status != "N":
        raise RuntimeError(f"ASI 读取坐标前的忙闲回复异常：{status!r}")
    positions = {}
    for axis in ("X", "Y"):
        reply = control.send_xy(f"W {axis}")
        parts = reply.split()
        if len(parts) != 2 or parts[0] != ":A":
            raise RuntimeError(f"ASI 位置回复异常：{reply}")
        try:
            position = float(parts[1]) / XY_UNITS_PER_MM
            xy_units(position)
        except ValueError as error:
            raise RuntimeError(f"ASI {axis} 坐标回复异常：{reply!r}") from error
        positions[axis.lower() + "_mm"] = position
    return positions


def stop(control):
    """HALT 的中止通知与确认可能粘在一起，也可能分成两行。"""
    reply = control.send_xy("\\")
    # 本机曾返回 N-21:A；-21 仅在主动 HALT 时是预期回复。
    stop_reply = r"(?:(?::?N-21|:?A)\s*)+"
    if not re.fullmatch(stop_reply, reply):
        raise RuntimeError(f"ASI 停止回复异常：{reply}")
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        control.xy_ser.write(b"/\r")
        # 等这一次 / 的状态；消化残留的 HALT 确认，不额外堆积查询。
        while time.monotonic() < deadline:
            reply = control.read_reply(
                control.xy_ser,
                timeout=max(0.01, deadline - time.monotonic())
            )
            reply = re.sub("^" + stop_reply, "", reply)
            if reply:
                break
        if reply == "N":
            return
        if reply != "B":
            raise RuntimeError(f"ASI 停止状态异常：{reply}")
        time.sleep(0.02)
    raise TimeoutError("无法确认 ASI 已停止，请检查控制器")

def move_absolute(control, target, timeout):
    # 直连也是绝对目标，等空闲并回读两轴，不累计鼠标或规划坐标。
    control.view_context_id = uuid.uuid4().hex
    control.xy_position_mm = None
    completed = False
    try:
        command = "M " + " ".join(f"{axis}={xy_units(target[axis.lower() + '_mm'])}" for axis in ("X", "Y"))
        if control.send_xy(command) != ":A":
            raise RuntimeError("ASI 未接受绝对定位")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if control.should_stop():
                return False
            reply = control.send_xy("/")
            if reply == "N":
                control.read_xy_position()
                control.xy_motion_result = {"wire_request_id": control.request_context.get("request_id"), "wire_status": "DONE"}
                completed = True
                return True
            if reply != "B":
                raise RuntimeError("ASI 忙闲回复异常")
            control.cancel_motion.wait(0.02)
        raise TimeoutError("ASI 绝对定位超时")
    finally:
        if not completed:
            control.halt_xy()


def move_relative(control, axis, distance_mm):
    if control.should_stop():
        return False
    # 斜向长按在同一条 R 中带 X/Y；不轮流移动两轴。
    distances = list(zip(("X", "Y"), distance_mm)) if axis == "XY" else [(axis, distance_mm)]
    parts = [f"{a}={round(d * XY_UNITS_PER_MM)}" for a, d in distances if d != 0]
    if not parts:
        return True
    # 长按独立受 5 秒约束，不能按其有限远端距离拒绝很低的合法速度。
    timeout = JOG_MAX_SECONDS + 1 if control.jogging else control.xy_timeout(distances)
    control.view_context_id = uuid.uuid4().hex  # 已尝试 XY 移动，错误后也不能沿用旧视野
    completed = False
    try:
        control.xy_motion_result["motion_write_started"] = True
        reply = control.send_xy("R " + " ".join(parts))
        if reply != ":A":
            raise RuntimeError(f"ASI 未接受移动：{reply}")
        # :A 只说明接收成功，还需要等 / 返回 N。
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if control.should_stop():
                return False
            reply = control.send_xy("/")
            if reply == "N":
                completed = True
                return True
            if reply != "B":
                raise RuntimeError(f"ASI 状态异常：{reply}")
            control.cancel_motion.wait(0.02)
        raise TimeoutError(f"ASI 运动等待超过 {timeout:.1f} 秒")
    finally:
        if not completed:
            control.halt_xy()
            control.xy_motion_result["stop_confirmed"] = True


def motion_timeout(control, distances):
    seconds = []
    for axis, distance in distances:
        if not distance:
            continue
        speed = control.xy_speed.get(axis, 0)
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError(f"缺少 {axis} 的有效速度回读，未发送运动")
        seconds.append(abs(distance) / speed)
    timeout = max(XY_MOVE_TIMEOUT, 1.5 * max(seconds, default=0) + 2)
    if timeout > XY_MAX_TIMEOUT:
        raise ValueError("预计 XY 移动超过 600 秒，请减小距离或提高速度；未发送运动")
    return timeout

def set_speed(control, axis, value):
    reply = control.send_xy(f"S {axis}={value:.5f}")
    if reply != ":A":
        raise RuntimeError(f"ASI 未接受速度设置：{reply}")
    reply = control.send_xy(f"S {axis}?")
    match = re.search(rf"\b{axis}\s*=\s*([-+\d.eE]+)", reply)
    return float(match[1]) if match else 0


def finish_manual(control, context, result):
    proof = control.xy_motion_result
    if context["owner"] != "manual" or not proof.get("motion_write_started"):
        control.read_xy_position()
        return
    if result["status"] == "completed":
        control.read_manual_xy_position(until_release=True)
        if not control.cancel_motion.is_set():
            return
        control.halt_xy()
        proof["stop_confirmed"] = True
        result["status"] = "cancelled"
    if not proof.get("stop_confirmed"):
        raise RuntimeError("ASI 停止未确认，无法确认 XY 坐标")
    control.read_manual_xy_position()


def poll_events(control):
    pass  # 直连只读取对应查询的回复，没有 MCU BOOT 事件。


def close_on_error(control, error):
    return True
