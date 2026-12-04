# G474 v1：报文收发、会话、完成/停止和只读锁；只由 Control 工作线程调用。
import math
import re
import time
import uuid
from decimal import Decimal

import serial
from ASI import JOG_MAX_SECONDS, xy_units

MOTION_REQUIRES_READY = True
STOP_WHEN_IDLE = True
KEEP_PORT_ON_CHECK_ERROR = True
CONNECTION_MESSAGE = "G474 v1 XY 已连接：{port}，沿用 ASI 速度"
POSITION_SOURCE = "g474_asi_readback"


def parse_xy_reply(line):
    """v1 回复严格检查字段；请求号匹配由持有串口的 worker 完成。"""
    parts = line.split(" ")
    if line == "BOOT V=1":
        return "BOOT", None, {}
    if len(parts) < 2 or not re.fullmatch(r"[0-9a-f]{16}\.(0|[1-9][0-9]{0,9})|-", parts[1]):
        raise RuntimeError("当前固件为只读或不支持 v1：" + line[:100])
    verb, request_id = parts[:2]
    if request_id != "-" and int(request_id.split(".")[1]) > 4294967295:
        raise RuntimeError("XY 回复请求号溢出")
    fields = {}
    for part in parts[2:]:
        if part.count("=") != 1:
            raise RuntimeError("XY 回复字段错误")
        key, value = part.split("=")
        if not value or key in fields:
            raise RuntimeError("XY 回复字段为空或重复")
        fields[key] = value
    schemas = {"ACK": [set()], "DONE": [{"X_MM", "Y_MM"}], "ERR": [{"CODE"}],
        "CANCELLED": [{"REASON"}], "OK": [{"V", "CAPS"}, {"MODEL", "XY", "VX_MM_S", "VY_MM_S"},
            {"MODEL", "XY", "VX_MM_S", "VY_MM_S", "MOTION"},
            {"X_MM", "Y_MM"}, {"AXIS", "MM_S"}, {"XY"}]}
    if set(fields) not in schemas.get(verb, []):
        raise RuntimeError("XY 回复含缺失或未知字段")
    if "MOTION" in fields and fields["MOTION"] != "LOCKED":
        raise RuntimeError("XY 核对回复含无效的运动锁状态")
    for key, value in list(fields.items()):
        if key in ("X_MM", "Y_MM", "VX_MM_S", "VY_MM_S", "MM_S"):
            decimals = 4 if key in ("X_MM", "Y_MM") else 5
            if not re.fullmatch(r"-?[0-9]+(?:\.[0-9]{1," + str(decimals) + r"})?", value):
                raise RuntimeError("XY 回复不是有效定点数：" + key)
            number = float(value)
            if not math.isfinite(number) or (decimals == 4 and not -2147483648 <= Decimal(value) * 10000 <= 2147483647):
                raise RuntimeError("XY 回复数值溢出")
            fields[key] = number
    return verb, request_id, fields


def read_reply(control, timeout):
    """半行跨轮询保留；超长/非法字节整行丢弃，不能接收截断前缀。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        char = control.xy_ser.read(1)
        if char in (b"\r", b"\n"):
            if control.xy_discard:
                control.xy_rx.clear()
                control.xy_discard = False
                raise RuntimeError("XY 协议行超长或含非法字节")
            if control.xy_rx:
                line = control.xy_rx.decode("ascii")
                control.xy_rx.clear()
                if line == "BOOT V=1":
                    control.xy_session = None
                    control.xy_protocol_ready = False
                    control.invalidate_xy("G474 重启，旧任务结果未知，请重新核对")
                    raise RuntimeError("收到 G474 BOOT，旧会话已撤销")
                return parse_xy_reply(line)
        elif char:
            if not 32 <= char[0] <= 126 or len(control.xy_rx) >= 127:
                control.xy_discard = True
            if not control.xy_discard:
                control.xy_rx.extend(char)
    return None

def write_packet(control, packet):
    """所有发送（包括 KEEP）都检查整包写入，失败后先恢复行边界。"""
    try:
        written = control.xy_ser.write(packet)
        if written != len(packet):
            raise serial.SerialTimeoutException(f"XY 串口短写：{written}/{len(packet)} 字节")
    except Exception:
        control.xy_tx_uncertain = True
        control.xy_motion_result["write_uncertain"] = True
        if control.xy_motion_result.get("wire_request_id"):
            control.xy_motion_result.update(motion_outcome_unknown=True, wire_status="UNKNOWN")
        raise


def restore_boundary(control):
    # NUL 先让 feed() 丢弃整行，再用 CR/LF 收尾；不提交合法的残留前缀。
    write_packet(control, b"\x00\r\n")
    control.xy_tx_uncertain = False
    control.xy_motion_result["resync_status"] = "discarded_partial_line"


def write(control, verb, fields="", request_id=None):
    if control.xy_session is None:
        raise ValueError("G474 尚未握手，请重新核对 XY")
    if verb == "KEEP":
        if not request_id or fields or control.xy_tx_uncertain:
            raise ValueError("KEEP 缺少当前请求号或发送边界尚未恢复")
        write_packet(control, f"KEEP {request_id}\r\n".encode("ascii"))
        return request_id
    if control.xy_tx_uncertain:
        raise RuntimeError("XY 发送边界未确认，请先停止或重新核对")
    if verb == "HELLO":
        number = 0
    else:
        if control.xy_sequence >= 4294967295:
            control.invalidate_xy("请求序号已用尽，请重新连接")
            raise ValueError("XY 请求序号已用尽")
        control.xy_sequence += 1
        number = control.xy_sequence
    request_id = f"{control.xy_session}.{number}"
    data = f"{verb} {request_id}" + (" " + fields if fields else "")
    if len(data) > 127:
        raise ValueError("XY 请求行过长")
    packet = (data + "\r\n").encode("ascii")
    motion = verb in ("MOVE_ABS", "MOVE_REL", "JOG")
    if motion:
        control.xy_motion_result["wire_request_id"] = request_id
    if verb == "STOP":
        control.xy_motion_result["stop_request_id"] = request_id
    write_packet(control, packet)
    return request_id

def poll_events(control):
    """快照前也消化已到达的 BOOT，不能让连续任务饿住空闲事件检查。"""
    if control.xy_ser is None:
        return
    deadline = time.monotonic() + 0.05
    while time.monotonic() < deadline and (control.xy_ser.in_waiting or control.xy_rx):
        if read_reply(control, min(0.01, max(0.001, deadline - time.monotonic()))) is not None:
            control.text_ready.emit("忽略 XY 空闲期间的迟到回复")

def request(control, verb, fields="", timeout=4, interruptible=True):
    if control.xy_tx_uncertain:
        restore_boundary(control)
    if verb == "STOP" and control.xy_session is None:
        # BOOT 后先建立新会话，只为显式/故障停止，不开放运动。
        control.xy_session, control.xy_sequence = uuid.uuid4().hex[:16], 0
        control.xy_connection_id = uuid.uuid4().hex
        if request(control, "HELLO", "V=1", 2, interruptible=False) != {"V": "1", "CAPS": "XY"}:
            control.xy_session = None
            raise RuntimeError("停止前无法建立 v1 会话")
        control.xy_protocol_ready = True
    request_id = write(control, verb, fields)
    if verb == "STOP":
        control.xy_motion_result["stop_request_id"] = request_id
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if interruptible and verb != "STOP" and control.cancel_motion.is_set():
            if request(control, "STOP") != {"XY": "IDLE"}:
                raise RuntimeError("XY 停止未确认")
            raise InterruptedError("XY 查询/设置已取消，请重新核对")
        reply = read_reply(control, min(0.05, max(0.001, deadline - time.monotonic())))
        if reply is None:
            continue
        kind, reply_id, values = reply
        if reply_id != request_id:
            control.text_ready.emit("忽略 XY 迟到/其他请求回复：" + str(reply_id))
            continue
        if kind == "ERR":
            if verb == "STOP":
                control.xy_motion_result["stop_error_code"] = values["CODE"]
            raise RuntimeError("G474 " + values["CODE"])
        expected = {"HELLO": {"V", "CAPS"}, "CHECK_XY": {"MODEL", "XY", "VX_MM_S", "VY_MM_S"},
            "GET_XY": {"X_MM", "Y_MM"}, "SET_SPEED": {"AXIS", "MM_S"}, "STOP": {"XY"}}
        allowed = [expected[verb]]
        if verb == "CHECK_XY":
            allowed.append(expected[verb] | {"MOTION"})
        if kind != "OK" or set(values) not in allowed:
            raise RuntimeError("G474 请求的终态或字段不匹配：" + verb)
        if verb == "STOP":
            control.xy_motion_result["stop_confirmed"] = values == {"XY": "IDLE"}
        return values
    raise TimeoutError("G474 " + verb + " 等待超时")

def check(control):
    control.invalidate_xy("正在握手和只读核对")
    control.xy_protocol_ready = False
    control.xy_session, control.xy_sequence = uuid.uuid4().hex[:16], 0
    control.xy_connection_id = uuid.uuid4().hex
    control.xy_rx.clear()
    control.xy_discard = False
    hello = request(control, "HELLO", "V=1", 2)
    if hello != {"V": "1", "CAPS": "XY"}:
        raise RuntimeError("G474 版本或 XY 能力不匹配")
    control.xy_protocol_ready = True
    checked = request(control, "CHECK_XY", timeout=8)
    if ("MS2000" not in checked["MODEL"].upper().replace("-", "") or checked["XY"] not in ("IDLE", "BUSY")
            or checked["VX_MM_S"] <= 0 or checked["VY_MM_S"] <= 0):
        raise RuntimeError("G474 的 ASI 型号、速度或空闲检查未通过；可先按停止")
    control.xy_checked = True
    control.xy_motion_locked = checked.get("MOTION") == "LOCKED"
    for axis in ("X", "Y"):
        control.xy_speed[axis] = checked[f"V{axis}_MM_S"]
        control.speed_ready.emit(axis, control.xy_speed[axis])
    if checked["XY"] == "BUSY":
        control.xy_position = "ASI 正忙，坐标未读取；可显式停止后查询"
        return
    control.read_xy_position()

def move(control, verb, fields, timeout):
    if control.should_stop():
        return False
    control.xy_motion_result = {"motion_connection_id": control.xy_connection_id}
    control.view_context_id = uuid.uuid4().hex  # 写串口前即撤销旧同视野回位条件
    control.xy_position_mm = None
    control.xy_read_time = None
    request_id = None
    acknowledged = False
    deadline = time.monotonic() + 2
    stop_id = terminal = stop_reply = None
    motion_error = stop_error = None
    keep_sent = time.monotonic()
    try:
        # write 本身可能超时，但设备已经收到部分或整行；也必须进入停止收尾。
        request_id = write(control, verb, fields)
        while True:
            now = time.monotonic()
            if control.should_stop() and stop_id is None:
                stop_id = write(control, "STOP")
                control.xy_motion_result["stop_request_id"] = stop_id
                deadline = now + 4
            if control.jogging and stop_id is None and not control.should_stop() and now - keep_sent >= 0.08:
                # KEEP 复用 JOG 号，不消耗新序号；不为已经松开的按钮续报。
                write(control, "KEEP", request_id=request_id)
                keep_sent = now
            if now >= deadline:
                raise TimeoutError("XY 停止未确认" if stop_id else "XY 等待 ACK/DONE 超时，结果未知")
            reply = read_reply(control, min(0.03, max(0.001, deadline - now)))
            if reply is None:
                continue
            kind, reply_id, values = reply
            if reply_id == stop_id:
                if stop_reply is not None:
                    continue
                if kind == "ERR":
                    stop_error = values["CODE"]
                    control.xy_motion_result["stop_error_code"] = stop_error
                    stop_reply = False
                elif kind == "OK" and values == {"XY": "IDLE"}:
                    stop_reply = True
                else:
                    raise RuntimeError("XY 停止未确认：" + str(values))
            elif reply_id == request_id:
                if terminal is not None:
                    control.text_ready.emit("忽略 XY 重复终态：" + request_id)
                    continue
                if kind == "ACK":
                    if not acknowledged:
                        acknowledged = True
                        if stop_id is None:
                            deadline = time.monotonic() + timeout + 8
                    continue
                if kind == "ERR":
                    motion_error = values["CODE"]
                    control.xy_motion_result.update(wire_status="ERR", wire_error_code=motion_error)
                    if stop_id is None:
                        raise RuntimeError("G474 " + motion_error)
                    terminal = "ERR"
                elif kind not in ("DONE", "CANCELLED") or not acknowledged:
                    raise RuntimeError("XY 缺少 ACK 或完成回复不匹配")
                if kind == "CANCELLED" and values["REASON"] not in ("STOP", "KEEP_TIMEOUT", "JOG_LIMIT"):
                    raise RuntimeError("XY 取消原因无效")
                terminal = kind
                control.xy_motion_result.update(wire_status=kind, **values)
                if kind == "DONE" and stop_id is None and not control.should_stop():
                    control.xy_position_mm = {"x_mm": values["X_MM"], "y_mm": values["Y_MM"]}
                    control.xy_read_time = time.monotonic_ns()
                    control.xy_position = f"X {values['X_MM']:.4f} mm，Y {values['Y_MM']:.4f} mm"
                    return True
                if kind == "CANCELLED" and stop_id is None:
                    return False
            else:
                control.text_ready.emit("忽略 XY 迟到/其他请求回复：" + str(reply_id))
            if terminal is not None and stop_reply is not None:
                if motion_error or stop_error:
                    raise RuntimeError("G474 " + str(motion_error or stop_error))
                control.xy_motion_result["stop_confirmed"] = stop_reply
                return False  # 取消之后到达的 DONE 也不能继续采集
    except Exception as motion_error:
        control.xy_motion_result["motion_outcome_unknown"] = True
        control.xy_motion_result.setdefault("stop_confirmed", False)
        control.invalidate_xy("运动结果未知；不重发运动，请停止并重新核对")
        if stop_id is None:
            try:
                # 只尝试一次独立恢复停止；部分 STOP/KEEP 也先丢弃残留行。
                stopped = request(control, "STOP")
                if stopped != {"XY": "IDLE"}:
                    raise RuntimeError("停止回复未确认空闲")
            except Exception as error:
                control.xy_motion_result["stop_confirmed"] = False
                control.xy_motion_result["stop_error"] = str(error)
                if control.xy_motion_result.get("write_uncertain"):
                    control.xy_motion_result.setdefault("resync_status", "unconfirmed")
                control.text_ready.emit("XY 停止未确认：" + str(error))
                message = f"{motion_error}；XY 停止未确认：{error}"
                if isinstance(motion_error, serial.SerialTimeoutException):
                    raise serial.SerialTimeoutException(message) from motion_error
                if isinstance(motion_error, serial.SerialException):
                    raise serial.SerialException(message) from motion_error
                raise RuntimeError(message) from motion_error
        raise

reconnect = check


def read_position(control, after_stop=False):
    values = request(control, "GET_XY", interruptible=not after_stop)
    return {"x_mm": values["X_MM"], "y_mm": values["Y_MM"]}


def move_absolute(control, target, timeout):
    fields = f"X_MM={target['x_mm']:.4f} Y_MM={target['y_mm']:.4f}"
    return move(control, "MOVE_ABS", fields, timeout)


def move_relative(control, axis, distance_mm):
    if control.should_stop():
        return False
    if control.jogging:
        directions = distance_mm if axis == "XY" else tuple(distance_mm if a == axis else 0 for a in ("X", "Y"))
        directions = tuple(0 if d == 0 else (1 if d > 0 else -1) for d in directions)
        return move(control, "JOG", f"DX={directions[0]} DY={directions[1]}", JOG_MAX_SECONDS)
    distances = distance_mm if axis == "XY" else tuple(distance_mm if a == axis else 0 for a in ("X", "Y"))
    for value in distances:
        xy_units(value)
    timeout = control.xy_timeout(list(zip(("X", "Y"), distances)))
    return move(control, "MOVE_REL", f"DX_MM={distances[0]:.4f} DY_MM={distances[1]:.4f}", timeout)


def stop(control):
    if request(control, "STOP") != {"XY": "IDLE"}:
        raise RuntimeError("XY 停止未确认")


def set_speed(control, axis, value):
    values = request(control, "SET_SPEED", f"AXIS={axis} MM_S={value:.5f}")
    if values["AXIS"] != axis:
        raise RuntimeError("速度回复轴不匹配")
    return values["MM_S"]


def finish_manual(control, context, result):
    if result["status"] == "cancelled":
        if (context["owner"] == "manual" and control.xy_motion_result.get("wire_status") == "CANCELLED"
                and control.xy_motion_result.get("REASON") == "STOP"
                and control.xy_motion_result.get("stop_confirmed")
                and not control.xy_motion_result.get("motion_outcome_unknown")):
            if (control.xy_motion_result.get("wire_request_id", "").split(".")[0] != control.xy_session
                    or control.xy_motion_result.get("motion_connection_id") != control.xy_connection_id):
                raise RuntimeError("停止后 XY 会话或连接改变，不能恢复手动运动")
            stopped_connection = (control.xy_session, control.xy_connection_id)
            control.read_xy_position(after_stop=True)
            if stopped_connection != (control.xy_session, control.xy_connection_id):
                raise RuntimeError("停止后回读期间 XY 会话或连接改变")
        else:
            control.xy_ready = False
    else:
        control.show_control_info(read_position=True)


def close_on_error(control, error):
    return (isinstance(error, serial.SerialException)
            and not (isinstance(error, serial.SerialTimeoutException)
                     and control.xy_motion_result.get("stop_confirmed")))
