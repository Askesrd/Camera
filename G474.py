# G474 v1：共用 XY/Z 报文、会话、保活及全局停止；只由 Control 工作线程调用。
import math
import re
import time
import uuid
from decimal import Decimal

import serial
from ASI import JOG_MAX_SECONDS, XY_UNITS_PER_MM, xy_units

MOTION_REQUIRES_READY = True
STOP_WHEN_IDLE = True
KEEP_PORT_ON_CHECK_ERROR = True
CONNECTION_MESSAGE = None
POSITION_SOURCE = "g474_asi_readback"
XY_DEFAULT_SPEED_MM_S = 5.0
XY_MIN_SPEED_MM_S = 0.00001
XY_MAX_SPEED_MM_S = 8.0
XY_DEFAULT_ACCEL_MS = 100
XY_SPEED_READBACK_EPS = 0.00093
XY_TARGET_TOLERANCE_UNITS = 50  # 与固件的到位检查一致，扫描可另设更严的容差。
XY_JOG_LIMIT_MM = 5.0
XY_STATE_FIELDS = {"RS_X", "RS_Y", "VX_MM_S", "VY_MM_S", "AC_X_MS", "AC_Y_MS"}
XY_CONFIRMED_ERRORS = {
    "AXIS_DISABLED": "ASI 轴未使能，检查驱动状态后重新读取 XY",
    "TARGET_MISMATCH": "XY 停下后未到达目标，请核对目标与实读位置",
    "PROFILE_MISMATCH": "速度或加减速时间与要求不符，请读取实际参数",
}
Z_REPORT_FIELDS = {"REQ", "EMITTED", "EXACT", "REF", "TOTAL"}
Z_CHECK_FIELDS = {"Z", "RATE_HZ", "PPR", "MAX_STEPS", "LEASE_MS", "REF"}


class FirmwareError(RuntimeError):
    def __init__(self, code):
        self.code = code
        explanation = {
            **XY_CONFIRMED_ERRORS,
            "READBACK_FAILED": "未取得有效的双轴位置回读",
            "STOP_UNCONFIRMED": "未取得完整的停止确认，运动保持禁用",
        }.get(code)
        super().__init__(f"G474 {code} · {explanation}" if explanation else "G474 " + code)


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
    schemas["DONE"].append(Z_REPORT_FIELDS)
    schemas["CANCELLED"].append(Z_REPORT_FIELDS | {"REASON"})
    schemas["ERR"].append(Z_REPORT_FIELDS | {"CODE"})
    schemas["OK"].extend([XY_STATE_FIELDS, Z_CHECK_FIELDS, Z_CHECK_FIELDS | {"MOTION"},
                          Z_REPORT_FIELDS | {"Z"}, {"REF", "TOTAL"}])
    field_names = set(fields)
    if field_names not in schemas.get(verb, []):
        raise RuntimeError("XY 回复含缺失或未知字段")
    if "MOTION" in fields and fields["MOTION"] != "LOCKED":
        raise RuntimeError("XY 核对回复含无效的运动锁状态")
    for key, value in list(fields.items()):
        if key in ("X_MM", "Y_MM", "VX_MM_S", "VY_MM_S", "MM_S"):
            if key in ("X_MM", "Y_MM"):
                decimals = 4
            else:
                decimals = 6 if field_names == XY_STATE_FIELDS else 5
            if not re.fullmatch(r"-?[0-9]+(?:\.[0-9]{1," + str(decimals) + r"})?", value):
                raise RuntimeError("XY 回复不是有效定点数：" + key)
            number = float(value)
            if not math.isfinite(number) or (decimals == 4 and not -2147483648 <= Decimal(value) * 10000 <= 2147483647):
                raise RuntimeError("XY 回复数值溢出")
            fields[key] = number
        elif key in ("RS_X", "RS_Y", "AC_X_MS", "AC_Y_MS"):
            limit = 255 if key.startswith("RS_") else 4294967295
            if not re.fullmatch(r"0|[1-9][0-9]*", value) or int(value) > limit:
                raise RuntimeError("XY 状态回读整数无效：" + key)
            fields[key] = int(value)
        elif key in ("REQ", "EMITTED", "TOTAL", "EXACT", "RATE_HZ", "PPR", "MAX_STEPS", "LEASE_MS"):
            if key == "TOTAL" and value == "UNKNOWN":
                continue
            if not re.fullmatch(r"-?(?:0|[1-9][0-9]*)", value):
                raise RuntimeError("Z 回复不是整数：" + key)
            fields[key] = int(value)
            if not -2147483648 <= fields[key] <= 2147483647:
                raise RuntimeError("Z 回复整数溢出：" + key)
    if "REF" in fields and fields["REF"] not in ("VALID", "INVALID"):
        raise RuntimeError("Z 回复参考状态无效")
    if "Z" in fields and fields["Z"] not in ("IDLE", "BUSY", "FAULT"):
        raise RuntimeError("Z 回复运行状态无效")
    if "EXACT" in fields:
        req, emitted = fields["REQ"], fields["EMITTED"]
        if (fields["EXACT"] not in (0, 1) or abs(req) > 10000 or abs(emitted) > abs(req)
                or req * emitted < 0 or (req == 0 and emitted != 0)):
            raise RuntimeError("Z 回复脉冲计数无效")
    if "TOTAL" in fields and ((fields["REF"] == "INVALID") != (fields["TOTAL"] == "UNKNOWN")):
        raise RuntimeError("Z 回复累计与参考状态不一致")
    return verb, request_id, fields


def read_reply(control, timeout):
    """半行跨轮询保留；超长/非法字节整行丢弃，不能接收截断前缀。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        service_reference(control)
        char = control.xy_ser.read(1)
        if char in (b"\r", b"\n"):
            if control.xy_discard:
                control.xy_rx.clear()
                control.xy_discard = False
                raise RuntimeError("XY 协议行超长或含非法字节")
            if control.xy_rx:
                line = control.xy_rx.decode("ascii")
                control.xy_rx.clear()
                if control.runtime:
                    control.runtime.wire("rx", line)
                if line == "BOOT V=1":
                    control.xy_session = None
                    control.xy_protocol_ready = False
                    control.xy_profile_supported = None
                    control.xy_profile = None
                    control.xy_speed.clear()
                    lose_z_reference(control, "G474 重启，旧参考失效")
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
    if control.runtime and not packet.startswith((b"KEEP_Z ", b"KEEP ")):
        control.runtime.wire("tx_attempt", packet.decode("ascii", "replace").strip())
    try:
        written = control.xy_ser.write(packet)
        if written != len(packet):
            raise serial.SerialTimeoutException(f"XY 串口短写：{written}/{len(packet)} 字节")
    except Exception:
        control.xy_tx_uncertain = True
        control.xy_motion_result["write_uncertain"] = True
        if control.xy_motion_result.get("wire_request_id"):
            control.xy_motion_result.update(motion_outcome_unknown=True, wire_status="UNKNOWN")
        lose_z_reference(control, "共用串口写入不确定")
        raise


def restore_boundary(control):
    # NUL 先让 feed() 丢弃整行，再用 CR/LF 收尾；不提交合法的残留前缀。
    write_packet(control, b"\x00\r\n")
    control.xy_tx_uncertain = False
    control.xy_motion_result["resync_status"] = "discarded_partial_line"


def write(control, verb, fields="", request_id=None):
    if control.xy_session is None:
        raise ValueError("G474 尚未握手，请重新核对 XY")
    if verb in ("KEEP", "KEEP_Z"):
        if not request_id or fields or control.xy_tx_uncertain:
            raise ValueError(verb + " 缺少当前请求号或发送边界尚未恢复")
        if verb == "KEEP_Z" and request_id != control.z_keep_id:
            raise ValueError("KEEP_Z 必须使用当前 REF_Z 的请求号")
        write_packet(control, f"{verb} {request_id}\r\n".encode("ascii"))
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
    motion = verb in ("MOVE_ABS", "MOVE_REL", "JOG", "MOVE_Z")
    if motion:
        control.xy_motion_result["wire_request_id"] = request_id
        control.xy_motion_result["motion_write_started"] = True
    if verb == "STOP":
        control.xy_motion_result["stop_request_id"] = request_id
    write_packet(control, packet)
    return request_id

def poll_events(control):
    """快照前也消化已到达的 BOOT，不能让连续任务饿住空闲事件检查。"""
    if control.xy_ser is None:
        return
    service_reference(control)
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
    connection = (control.xy_session, control.xy_connection_id)
    request_id = write(control, verb, fields)
    if verb == "STOP":
        control.xy_motion_result["stop_request_id"] = request_id
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if connection != (control.xy_session, control.xy_connection_id):
            raise RuntimeError("G474 请求期间会话或连接已改变：" + verb)
        if interruptible and verb != "STOP" and control.cancel_motion.is_set():
            if request(control, "STOP") != {"XY": "IDLE"}:
                raise RuntimeError("XY 停止未确认")
            raise InterruptedError("XY 查询/设置已取消，请重新核对")
        reply = read_reply(control, min(0.05, max(0.001, deadline - time.monotonic())))
        if reply is None:
            continue
        kind, reply_id, values = reply
        if connection != (control.xy_session, control.xy_connection_id):
            raise RuntimeError("G474 回读期间会话或连接已改变：" + verb)
        if reply_id != request_id:
            control.text_ready.emit("忽略 XY 迟到/其他请求回复：" + str(reply_id))
            continue
        if kind == "ERR":
            if verb == "STOP":
                control.xy_motion_result["stop_error_code"] = values["CODE"]
                lose_z_reference(control, "全局停止未确认：" + values["CODE"])
            raise FirmwareError(values["CODE"])
        expected = {"HELLO": {"V", "CAPS"}, "CHECK_XY": {"MODEL", "XY", "VX_MM_S", "VY_MM_S"},
            "GET_XY": {"X_MM", "Y_MM"}, "SET_SPEED": {"AXIS", "MM_S"}, "STOP": {"XY"},
            "GET_XY_STATE": XY_STATE_FIELDS, "APPLY_XY_DEFAULTS": XY_STATE_FIELDS,
            "CHECK_Z": Z_CHECK_FIELDS, "GET_Z": Z_REPORT_FIELDS | {"Z"}, "REF_Z": {"REF", "TOTAL"}}
        allowed = [expected[verb]]
        if verb in ("CHECK_XY", "CHECK_Z"):
            allowed.append(expected[verb] | {"MOTION"})
        if kind != "OK" or set(values) not in allowed:
            raise RuntimeError("G474 请求的终态或字段不匹配：" + verb)
        if verb == "STOP":
            control.xy_motion_result["stop_confirmed"] = values == {"XY": "IDLE"}
        control.g474_last_reply_id = request_id
        return values
    raise TimeoutError("G474 " + verb + " 等待超时")

def check(control):
    if control.z_backend == "g474":
        lose_z_reference(control, "重新握手，须人工重新建立 Z 参考")
        control.connection_id = uuid.uuid4().hex
        control.z_supported = False
        control.z_probe_done = False
        control.z_ser = None
    control.invalidate_xy("正在握手和只读核对")
    control.xy_protocol_ready = False
    control.xy_profile_supported = None
    control.xy_profile = None
    control.xy_speed.clear()
    control.xy_session, control.xy_sequence = uuid.uuid4().hex[:16], 0
    control.xy_connection_id = uuid.uuid4().hex
    control.xy_rx.clear()
    control.xy_discard = False
    hello = request(control, "HELLO", "V=1", 2)
    if hello != {"V": "1", "CAPS": "XY"}:
        raise RuntimeError("G474 版本或 XY 能力不匹配")
    control.xy_protocol_ready = True
    try:
        idle = check_device(control)
    except FirmwareError as error:
        if error.code != "BAD_REPLY":
            raise
        idle = False
        control.text_ready.emit(f"XY 核对未通过，继续只读参数 · {error}")
    if idle:
        try:
            control.read_xy_position()
        except FirmwareError as error:
            # 型号与单位已核对。位置读取失败时仍可读取参数并纠正速度。
            control.text_ready.emit(f"XY 位置未确认 · {error}")
    try:
        state = read_state(control)
    except (RuntimeError, TimeoutError) as error:
        if not control.xy_protocol_ready:
            raise
        control.text_ready.emit(f"XY 参数未核对 · {error}")
    else:
        # 旧 CHECK 会拒绝舍入为零的速度。设置权仍由固件核对型号、空闲和运动锁。
        if not control.xy_checked and state:
            control.xy_can_correct_low_speed = any(state[f"V{axis}_MM_S"] < XY_MIN_SPEED_MM_S for axis in "XY")
        problem = profile_problem(control)
        if problem:
            control.text_ready.emit(problem)
        elif control.xy_ready:
            control.text_ready.emit(f"G474 v1 已核对 XY：{control.xy_port}")
    if control.z_backend == "g474":
        check_z(control)


def check_device(control):
    checked = request(control, "CHECK_XY", timeout=8)
    if ("MS2000" not in checked["MODEL"].upper().replace("-", "") or checked["XY"] not in ("IDLE", "BUSY")
            or checked["VX_MM_S"] <= 0 or checked["VY_MM_S"] <= 0):
        raise RuntimeError("G474 的 ASI 型号、速度或空闲检查未通过；可先按停止")
    control.xy_checked = True
    control.xy_can_correct_low_speed = False
    control.xy_motion_locked = checked.get("MOTION") == "LOCKED"
    if control.xy_profile is None:
        for axis in ("X", "Y"):
            control.xy_speed[axis] = checked[f"V{axis}_MM_S"]
    if checked["XY"] == "BUSY":
        control.xy_position = "ASI 正忙，坐标未读取；可显式停止后查询"
    return checked["XY"] == "IDLE"


def profile_problem(control):
    if control.xy_profile_supported is False:
        return "当前 G474 固件缺少 XY 状态扩展，只读查询和停止可用"
    state = control.xy_profile
    if state is None:
        return "XY 速度、加减速时间或使能状态待核对"
    if any(not XY_MIN_SPEED_MM_S <= state[f"V{axis}_MM_S"] <= XY_MAX_SPEED_MM_S for axis in ("X", "Y")):
        return "XY 实读速度超出 0.00001–8 mm/s，请纠正后再移动"
    if any(state[f"AC_{axis}_MS"] != XY_DEFAULT_ACCEL_MS for axis in ("X", "Y")):
        return "XY 加减速时间须为 100 ms，可应用默认参数"
    if (state["RS_X"] | state["RS_Y"]) & 0x01:
        return "ASI 报告轴正在运动，可停止后刷新状态"
    return ""


def remember_state(control, values):
    control.xy_profile_supported = True
    control.xy_profile = dict(values)
    for axis in ("X", "Y"):
        control.xy_speed[axis] = values[f"V{axis}_MM_S"]
        control.speed_ready.emit(axis, control.xy_speed[axis])
    control.update_xy_ready()


def read_state(control, after_stop=False):
    control.xy_profile = None
    control.update_xy_ready()
    try:
        values = request(control, "GET_XY_STATE", timeout=9, interruptible=not after_stop)
    except FirmwareError as error:
        if error.code != "BAD_FRAME":
            control.xy_speed.clear()
            raise
        control.xy_profile_supported = False
        return None
    except (RuntimeError, TimeoutError, InterruptedError, serial.SerialException):
        control.xy_speed.clear()
        raise
    remember_state(control, values)
    return values


def refresh_position(control):
    control.xy_ready = False
    control.xy_position_mm = control.xy_read_time = None
    control.xy_position = "位置未确认"
    if control.xy_profile_supported is not False:
        try:
            read_state(control)
        except (RuntimeError, TimeoutError) as error:
            if not control.xy_protocol_ready:
                raise
            control.text_ready.emit(f"XY 参数未核对 · {error}")
    try:
        control.read_xy_position()
    except FirmwareError as error:
        if error.code != "NOT_READY" or not (control.xy_checked or control.xy_can_correct_low_speed):
            raise
        # 明确刷新时，在当前会话恢复固件的只读核对。保留共口 Z 参考。
        control.xy_coordinate_id = uuid.uuid4().hex
        control.view_context_id = uuid.uuid4().hex
        if not check_device(control):
            raise FirmwareError("BUSY") from error
        if control.xy_profile_supported is not False:
            read_state(control)
        control.read_xy_position()


def apply_defaults(control):
    if not control.xy_can_configure():
        raise ValueError("请先核对 G474 XY，确认固件支持参数设置")
    control.xy_profile = None
    control.xy_speed.clear()
    control.update_xy_ready()
    values = request(control, "APPLY_XY_DEFAULTS", timeout=12)
    remember_state(control, values)
    if any(not speed_matches(values[f"V{axis}_MM_S"], XY_DEFAULT_SPEED_MM_S)
           or values[f"AC_{axis}_MS"] != XY_DEFAULT_ACCEL_MS
           for axis in ("X", "Y")):
        control.xy_ready = False
        raise FirmwareError("PROFILE_MISMATCH")
    if (values["RS_X"] | values["RS_Y"]) & 0x01:
        raise FirmwareError("BUSY")
    return values

def move(control, verb, fields, timeout, target=None, axes="XY"):
    if control.should_stop():
        return False
    is_z = verb == "MOVE_Z"
    if not is_z:
        problem = control.xy_move_problem(axes)
        if problem:
            raise ValueError(problem)
        start = dict(control.xy_position_mm)
    z_before = control.z_steps
    z_requested = int(fields.split("=")[1]) if is_z else None
    reference = control.z_keep_id if is_z else None
    control.xy_motion_result = {"motion_connection_id": control.xy_connection_id,
        "motion_session": control.xy_session, "motion_was_ready": control.xy_ready,
        "motion_write_started": False}
    if is_z:
        control.z_motion_result = control.xy_motion_result
        control.z_position_known = False
        control.z_state = "BUSY"
    else:
        control.xy_motion_result.update(target_xy_mm=target, xy_start_mm=start)
        control.view_context_id = uuid.uuid4().hex  # XY 写串口前即撤销旧同视野条件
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
            if control.jogging and not is_z and stop_id is None and not control.should_stop() and now - keep_sent >= 0.08:
                # KEEP 复用 JOG 号，不消耗新序号；不为已经松开的按钮续报。
                write(control, "KEEP", request_id=request_id)
                keep_sent = now
            if now >= deadline:
                raise TimeoutError("XY 停止未确认" if stop_id else "XY 等待 ACK/DONE 超时，结果未知")
            reply = read_reply(control, min(0.03, max(0.001, deadline - now)))
            if reply is None:
                continue
            kind, reply_id, values = reply
            if stop_id is not None and reply_id == stop_id:
                if stop_reply is not None:
                    continue
                if kind == "ERR":
                    stop_error = values["CODE"]
                    control.xy_motion_result["stop_error_code"] = stop_error
                    lose_z_reference(control, "全局停止未确认：" + stop_error)
                    stop_reply = False
                elif kind == "OK" and values == {"XY": "IDLE"}:
                    stop_reply = True
                    control.xy_motion_result["stop_confirmed"] = True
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
                if is_z and Z_REPORT_FIELDS <= set(values):
                    if not acknowledged:
                        raise RuntimeError("Z 缺少 ACK，不能使用脉冲终态")
                    apply_z_report(control, values, z_requested, z_before, reference)
                if kind == "ERR":
                    motion_error = values["CODE"]
                    control.xy_motion_result.update(wire_status="ERR", wire_error_code=motion_error)
                    if stop_id is None:
                        raise FirmwareError(motion_error)
                    terminal = "ERR"
                elif kind not in ("DONE", "CANCELLED") or not acknowledged:
                    raise RuntimeError("XY 缺少 ACK 或完成回复不匹配")
                reasons = ("STOP", "KEEP_TIMEOUT", "LINK_ERROR") if is_z else ("STOP", "KEEP_TIMEOUT", "JOG_LIMIT")
                if kind == "CANCELLED" and values["REASON"] not in reasons:
                    raise RuntimeError("XY 取消原因无效")
                if kind in ("DONE", "CANCELLED") and ((Z_REPORT_FIELDS <= set(values)) != is_z):
                    raise RuntimeError("XY/Z 终态轴不匹配")
                terminal = kind
                control.xy_motion_result.update(wire_status=kind, **values)
                if kind == "DONE" and not is_z:
                    readback = {"x_mm": values["X_MM"], "y_mm": values["Y_MM"]}
                    control.xy_motion_result.update(xy_readback_mm=readback, xy_readback_source="motion_terminal")
                if kind == "DONE" and stop_id is None and not control.should_stop():
                    if is_z:
                        if (values["EMITTED"] != z_requested or not control.z_position_known
                                or not control.z_reference_confirmed):
                            raise RuntimeError("Z 完成计数或参考无效，不再派发")
                        return True
                    if target is not None:
                        check_target(start, target, readback)
                    control.remember_xy_position(readback)
                    return True
                if kind == "CANCELLED" and stop_id is None:
                    return False
            else:
                control.text_ready.emit("忽略 XY 迟到/其他请求回复：" + str(reply_id))
            if terminal is not None and stop_reply is not None:
                if motion_error or stop_error:
                    raise FirmwareError(stop_error or motion_error)
                control.xy_motion_result["stop_confirmed"] = stop_reply
                if is_z:
                    read_z(control)
                    if (control.z_state != "IDLE" or not control.z_position_known
                            or reference != control.z_keep_id):
                        raise RuntimeError("Z 停止后的计数/参考未确认")
                    control.read_xy_position(after_stop=True)
                return False  # 取消之后到达的 DONE 也不能继续采集
    except Exception as motion_error:
        if (not is_z and isinstance(motion_error, FirmwareError)
                and motion_error.code in XY_CONFIRMED_ERRORS and (stop_id is None or stop_reply is True)):
            record_xy_failure(control, motion_error.code)
            raise
        control.xy_motion_result["motion_outcome_unknown"] = True
        control.xy_motion_result.setdefault("stop_confirmed", False)
        lose_z_reference(control, "运动结果或全局停止不确定")
        control.invalidate_xy("运动结果未知；不重发运动，请停止并重新核对")
        if stop_id is None:
            try:
                # 只尝试一次独立恢复停止；部分 STOP/KEEP 也先丢弃残留行。
                stopped = request(control, "STOP")
                if stopped != {"XY": "IDLE"}:
                    raise RuntimeError("停止回复未确认空闲")
                if is_z and control.z_supported:
                    # 仅留诊断；未知动作不能由之后的 GET_Z 补成完成。
                    read_z(control)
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
    return move(control, "MOVE_ABS", fields, timeout, {key: target[key] for key in ("x_mm", "y_mm")})


def move_relative(control, axis, distance_mm):
    if control.should_stop():
        return False
    distances = distance_mm if axis == "XY" else tuple(distance_mm if a == axis else 0 for a in ("X", "Y"))
    if control.jogging:
        directions = tuple(0 if d == 0 else (1 if d > 0 else -1) for d in distances)
        distances = tuple(d * XY_JOG_LIMIT_MM for d in directions)
    axes = "".join(a for a, d in zip("XY", distances) if d)
    problem = control.xy_move_problem(axes)
    if problem:
        raise ValueError(problem)
    start = control.read_xy_position(after_stop=True)
    target = {key: (xy_units(start[key]) + xy_units(distance)) / XY_UNITS_PER_MM
              for key, distance in zip(("x_mm", "y_mm"), distances)}
    for value in target.values():
        xy_units(value)
    if control.jogging:
        return move(control, "JOG", f"DX={directions[0]} DY={directions[1]}", JOG_MAX_SECONDS, target, axes)
    timeout = control.xy_timeout(list(zip(("X", "Y"), distances)))
    return move(control, "MOVE_REL", f"DX_MM={distances[0]:.4f} DY_MM={distances[1]:.4f}", timeout, target, axes)


def check_target(start, target, readback):
    for axis in "XY":
        key = axis.lower() + "_mm"
        begin, end, actual = (xy_units(point[key]) for point in (start, target, readback))
        if abs(actual - end) > XY_TARGET_TOLERANCE_UNITS or (end != begin and (actual - begin) * (end - begin) <= 0):
            raise FirmwareError("TARGET_MISMATCH")


def record_xy_failure(control, code):
    proof = control.xy_motion_result
    proof.update(xy_error_code=code, xy_failure_confirmed=True)
    control.xy_ready = False
    try:
        if code in ("AXIS_DISABLED", "PROFILE_MISMATCH") and not control.should_stop():
            read_state(control)
        # 部分固件错误只带 CODE；允许一次只读位置查询作为诊断，不用它完成原运动。
        if "xy_readback_mm" not in proof and not control.should_stop():
            actual = read_position(control)
            proof.update(xy_readback_mm=actual, xy_readback_source="post_failure_query")
        if proof.get("xy_readback_mm") is not None:
            actual = proof["xy_readback_mm"]
            control.xy_position = f"故障回读 X {actual['x_mm']:.4f} mm，Y {actual['y_mm']:.4f} mm"
    except (RuntimeError, TimeoutError, InterruptedError) as error:
        proof["xy_diagnostic_error"] = str(error)
    finally:
        control.xy_ready = False


def stop(control):
    if request(control, "STOP") != {"XY": "IDLE"}:
        raise RuntimeError("XY 停止未确认")
    if control.z_backend == "g474" and control.z_supported:
        read_z(control)


def set_speed(control, axis, value):
    if axis not in ("X", "Y") or not XY_MIN_SPEED_MM_S <= value <= XY_MAX_SPEED_MM_S:
        raise ValueError("速度设置超出 0.00001–8 mm/s，未下发")
    if not control.xy_can_configure():
        raise ValueError("请先核对 G474 XY，确认固件支持参数设置")
    control.xy_profile = None
    control.xy_speed.pop(axis, None)
    control.update_xy_ready()
    values = request(control, "SET_SPEED", f"AXIS={axis} MM_S={value:.5f}")
    if values["AXIS"] != axis:
        raise RuntimeError("速度回复轴不匹配")
    state = read_state(control)
    speed = state[f"V{axis}_MM_S"] if state else None
    requested = float(f"{value:.5f}")
    if (not speed_matches(values["MM_S"], requested) or speed is None
            or not speed_matches(speed, requested)):
        control.xy_ready = False
        raise FirmwareError("PROFILE_MISMATCH")
    return speed


def speed_matches(actual, requested):
    return (XY_MIN_SPEED_MM_S <= actual <= XY_MAX_SPEED_MM_S
            and abs(actual - requested) <= XY_SPEED_READBACK_EPS + 1e-12)


def finish_manual(control, context, result):
    proof = control.xy_motion_result
    if (result["status"] == "cancelled" and not proof.get("motion_write_started")
            and not proof.get("wire_request_id") and not proof.get("write_uncertain")
            and not control.xy_tx_uncertain and proof.get("motion_was_ready")
            and proof.get("motion_connection_id") == control.xy_connection_id
            and proof.get("motion_session") == control.xy_session
            and control.xy_ready and control.xy_checked and control.xy_protocol_ready
            and not control.xy_motion_locked):
        # 明确还没尝试写运动字节；保留原就绪，不补发运动，也不清自动任务取消。
        proof["cancelled_before_motion_write"] = True
        return
    terminal = proof.get("wire_status")
    manual_terminal = (context["owner"] == "manual" and not proof.get("motion_outcome_unknown")
                       and (terminal == "DONE" or (terminal == "CANCELLED" and proof.get("REASON") == "STOP")))
    if manual_terminal and (proof.get("wire_request_id", "").split(".")[0] != control.xy_session
                            or proof.get("motion_connection_id") != control.xy_connection_id):
        raise RuntimeError("运动后 XY 会话或连接改变，不能恢复手动运动")

    if result["status"] == "completed":
        if manual_terminal:
            actual = control.read_manual_xy_position(until_release=True)
        else:
            actual = control.read_xy_position(after_stop=True)
        if not (manual_terminal and control.cancel_motion.is_set()):
            if proof.get("target_xy_mm") is not None:
                try:
                    check_target(proof["xy_start_mm"], proof["target_xy_mm"], actual)
                except FirmwareError as error:
                    proof.update(xy_readback_mm=actual, xy_readback_source="post_motion_query")
                    control.xy_position_mm = control.xy_read_time = None
                    record_xy_failure(control, error.code)
                    raise
            return
        result["status"] = "cancelled"

    # DONE 回读期间松键也要取得本号 STOP 的确认，随后从头读取一对新坐标。
    if manual_terminal and terminal == "DONE" and control.cancel_motion.is_set() and not proof.get("stop_confirmed"):
        stop(control)
    if not (manual_terminal and proof.get("stop_confirmed")):
        control.xy_ready = False
        return
    stopped_connection = (control.xy_session, control.xy_connection_id)
    control.read_manual_xy_position()
    read_state(control, after_stop=True)
    if stopped_connection != (control.xy_session, control.xy_connection_id):
        raise RuntimeError("停止后回读期间 XY 会话或连接改变")


def close_on_error(control, error):
    return (isinstance(error, serial.SerialException)
            and not (isinstance(error, serial.SerialTimeoutException)
                     and control.xy_motion_result.get("stop_confirmed")))


def lose_z_reference(control, reason):
    if control.z_backend != "g474":
        return
    control.z_position_known = False
    if control.z_reference_confirmed or control.z_keep_id:
        control.invalidate_z_reference(reason)
    else:
        control.z_keep_id = None
        control.z_hardware_confirmed = False


def service_reference(control):
    """串口仍由同一 worker 持有；读回复与空闲轮询均服务 80 ms 保活。"""
    if control.z_backend != "g474" or not control.z_keep_id:
        return
    elapsed = time.monotonic() - control.z_keep_sent
    lease = control.z_capabilities.get("LEASE_MS", 400) / 1000
    if elapsed >= lease:
        control.last_keep_interval_ms = round(elapsed * 1000, 2)
        lose_z_reference(control, "PC 未及时保活，旧参考不能复活")
        raise TimeoutError("G474 Z 保活超时，参考失效；不续扫")
    if elapsed >= 0.08:
        control.last_keep_interval_ms = round(elapsed * 1000, 2)
        write(control, "KEEP_Z", request_id=control.z_keep_id)
        control.z_keep_sent = time.monotonic()


def check_z(control):
    """本地能力探测不建立参考，不将固件能力作为驱动器接线证据。"""
    control.z_supported = False
    control.z_probe_done = True
    try:
        values = request(control, "CHECK_Z", interruptible=False)
    except FirmwareError as error:
        if error.code == "BAD_FRAME":
            control.z_ser = None
            control.text_ready.emit("当前 G474 固件仅支持 XY；Z 未启用")
            return False
        raise
    control.z_capabilities = dict(values)
    control.z_state = values["Z"]
    control.z_supported = True
    control.z_ser = control.xy_ser  # 只是别名，不再打开或消费一条独立串口。
    if values.get("MOTION") == "LOCKED":
        control.xy_motion_locked = True
        control.xy_ready = False
    if any(values.get(k) != v for k, v in {"RATE_HZ": 1000, "PPR": 3200, "MAX_STEPS": 10000, "LEASE_MS": 400}.items()):
        control.z_supported = False
        lose_z_reference(control, "Z 固件参数与当前协议不符")
        control.text_ready.emit("G474 Z 脉冲配置不匹配，仅保留 XY 与只读查询")
        return False
    read_z(control)
    return True


def read_z(control):
    values = request(control, "GET_Z", timeout=1, interruptible=False)
    control.z_report = dict(values)
    control.z_state = values["Z"]
    if control.z_keep_id:
        if (values["REF"] != "VALID" or values["EXACT"] != 1 or values["Z"] != "IDLE"
                or values["TOTAL"] != control.z_steps):
            lose_z_reference(control, "Z 只读核验的计数或参考与本次累计不一致")
    return values


def reference_z(control):
    if (not control.z_supported or not control.xy_ready or control.xy_motion_locked
            or control.xy_ser is None or not control.xy_ser.is_open):
        raise ValueError("请先核对 G474/ASI，锁定状态不能建立 Z 参考")
    read_z(control)
    if control.z_state != "IDLE":
        raise ValueError("Z 未空闲或存在故障，不能建立参考")
    lose_z_reference(control, "操作者明确建立新的零参考")
    started = time.monotonic()
    values = request(control, "REF_Z")
    if values != {"REF": "VALID", "TOTAL": 0}:
        raise RuntimeError("G474 未确认新的 Z 零参考")
    control.z_keep_id = control.g474_last_reply_id
    control.last_keep_interval_ms = None
    control.z_keep_sent = started
    control.z_reference_id = control.z_keep_id
    control.z_reference_confirmed = True
    control.z_hardware_confirmed = True
    control.z_steps = 0
    control.z_position_known = True
    control.z_marks.clear()
    control.allowed_z_range = None
    service_reference(control)
    read_z(control)
    if not control.z_position_known:
        raise RuntimeError("新 Z 参考已失效，请检查连接后重新确认")


def apply_z_report(control, values, requested, before, reference):
    control.z_report = dict(values)
    control.z_motion_result["z_report"] = dict(values)
    control.z_motion_result["emitted_steps"] = values["EMITTED"]
    control.z_motion_result["count_exact"] = values["EXACT"] == 1
    control.z_state = "FAULT" if values["EXACT"] == 0 else "IDLE"
    if values["REQ"] != requested:
        raise RuntimeError("Z 终态的请求脉冲与本次目标不符")
    if (values["EXACT"] == 1 and values["REF"] == "VALID" and reference
            and reference == control.z_keep_id and control.z_reference_confirmed):
        if values["TOTAL"] != before + values["EMITTED"]:
            raise RuntimeError("Z 终态累计与本次已发脉冲不符")
        control.z_steps = values["TOTAL"]
        control.z_position_known = True
    else:
        lose_z_reference(control, "Z 终态参考失效或完整脉冲数不确定")


def move_z(control, steps):
    if type(steps) is not int or not 0 < abs(steps) <= 10000:
        raise ValueError("Z 每次必须为非零整数且不超过 10000 脉冲")
    read_z(control)
    if not control.position_snapshot()["z_motion_ready"]:
        raise ValueError("Z 参考或控制器未就绪，不能发送运动")
    if not -2147483648 <= control.z_steps + steps <= 2147483647:
        raise ValueError("Z 累计超出 int32，未发送运动")
    return move(control, "MOVE_Z", f"STEPS={steps}", 2 + abs(steps) / 1000)
