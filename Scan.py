# 一次只处理一个点。此线程调度现有 worker，不接触串口或相机 SDK 句柄。
import copy
import json
import math
import queue
import shutil
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import cv2 as cv
import numpy as np
import Calibration as cal
from PyQt5.QtCore import QThread, Qt, pyqtSignal

from Control import MAX_Z_MOVE_STEPS, MAX_XY_MOVE_MM, Z_CHUNK_STEPS, Z_REFERENCE_FIELDS, check_z_target, xy_units
from Laplacian import tenengrad
from ScanStorage import create_session, create_run, write_json, write_image, commit_sample, read_run


MAX_SCAN_POINTS = 2000


def point_target(run, record):
    """只接受当前 Run 内已提交的真实点，不使用曲线插值或理论微米数。"""
    target = record.get("target_steps")
    if (run.get("scan_kind", "z") != "z" or not isinstance(run.get("run_id"), str) or not run["run_id"]
            or record.get("run_id") != run["run_id"] or type(record.get("sample_id")) is not int
            or record["sample_id"] < 0 or record.get("capture_status") != "committed"
            or type(target) is not int or type(record.get("acknowledged_steps")) is not int or record["acknowledged_steps"] != target
            or record.get("z_reference_id", run.get("z_reference_id")) != run.get("z_reference_id")):
        raise ValueError("所选记录缺少有效的已提交整数位置")
    return target


def best_focus_point(run, records):
    valid = []
    for record in records:
        try:
            point_target(run, record)
            score = record.get("focus_score")
            if (type(score) in (int, float) and math.isfinite(score)
                    and record.get("image_status", "ok") == "ok"):
                valid.append(record)
        except (ValueError, KeyError, TypeError):
            continue
    if not valid:
        raise ValueError("当前 Z 扫描没有有效的已提交采样点")
    return max(valid, key=lambda r: (r["focus_score"], -r["sample_id"]))


# 只有取用高度允许换视野。精扫、常规回位和真正发运动时仍核对完整参考。
XY_CONTEXT = ("xy_connection_id", "xy_coordinate_id", "xy_session")


def height_target(run, record, position, sample_name):
    target = point_target(run, record)
    score = record.get("focus_score")
    if (record.get("image_status", "ok") != "ok" or type(score) not in (int, float)
            or not math.isfinite(score)):
        raise ValueError("原图缺失、损坏或评分无效，不能采用此点")
    if (run.get("sample_name") or "").strip() != sample_name:
        raise ValueError("样品名称与所选 Z 轮次不符，请核对是否为同一样品")
    if not run.get("view_context_id") or any(k in run and run[k] != position.get(k) for k in XY_CONTEXT):
        raise ValueError("扫描后的 XY 连接或坐标系已改变，请重新核对高度")
    check_z_target(position, target, dict(run, view_context_id=position.get("view_context_id")))
    return target


def make_xy_focus(position, sample_name, *, run=None, record=None, target=None):
    """当前位置直接采用。输入或选点在成功定位后生成待人工确认的来源。"""
    if run is not None:
        target = height_target(run, record, position, sample_name)
        source = {"kind": "scan", "run_id": run["run_id"], "sample_id": record["sample_id"],
                  "focus_score": record["focus_score"], "source_view_id": run.get("view_context_id")}
    elif target is not None:
        check_z_target(position, target)
        source = {"kind": "input"}
    else:
        if position.get("motion_busy") or position.get("control_owner") != "manual":
            raise ValueError("请等待运动和当前任务结束")
        target = position.get("z_command_steps")
        source = {"kind": "current"}
    source.update(target_steps=target, sample_name=sample_name, confirmed=source["kind"] == "current",
                  explicit_revisit=source["kind"] != "current",
                  context={key: position.get(key) for key in (*Z_REFERENCE_FIELDS, *XY_CONTEXT, "z_motion_index")})
    check_xy_focus(source, position, sample_name, pending=True)
    return source


def check_xy_focus(source, position, sample_name=None, *, pending=False):
    if not isinstance(source, dict) or source.get("kind") not in ("current", "input", "scan"):
        raise ValueError("请使用当前 Z，或定位后确认用于 XY")
    if not pending and source.get("confirmed") is not True:
        raise ValueError("请先查看实时画面，确认采用此高度")
    if source["kind"] != "current" and source.get("explicit_revisit") is not True:
        raise ValueError("此高度尚未完成显式定位")
    if source["kind"] == "scan" and (not source.get("run_id") or type(source.get("sample_id")) is not int
                                     or source["sample_id"] < 0):
        raise ValueError("缺少有效的 Z 轮次或点号")
    if sample_name is not None and source.get("sample_name") != sample_name:
        raise ValueError("样品名称已改变，请重新确认高度")
    context = source["context"]
    check_z_target(position, reference=dict(context, view_context_id=position.get("view_context_id")))
    if any(context.get(key) != position.get(key) for key in (*XY_CONTEXT, "z_motion_index")):
        raise ValueError("连接、坐标系或 Z 已改变，请重新确认高度")
    if (not position.get("z_motion_ready", True) or type(position.get("z_command_steps")) is not int
            or type(source.get("target_steps")) is not int or source["target_steps"] != position["z_command_steps"]):
        raise ValueError("Z 未就绪或已改变，请重新确认高度")


def disk_budget(directory, required):
    """只查询输出目录所在卷。预览时不创建目录，正式开始前再次读取。"""
    if not str(directory).strip():
        raise ValueError("请选择输出目录")
    path = Path(directory).expanduser().resolve()
    while not path.exists() and path.parent != path:
        path = path.parent
    if not path.is_dir():
        raise ValueError("保存路径不是可用目录")
    free = shutil.disk_usage(path).free
    missing = max(0, required - free)
    text = f"可用 {free / 2**30:.2f} GiB · 保守预算 {required / 2**30:.2f} GiB"
    if missing:
        gap = f"{missing / 2**30:.2f}" if missing >= .01 * 2**30 else "< 0.01"
        text += f"\n磁盘空间不足，缺口 {gap} GiB"
    return missing, text


def check_scan_image(width, height, roi):
    if any(type(v) is not int or v <= 0 for v in (width, height)):
        raise ValueError("相机尺寸无效")
    if roi is not None and (len(roi) != 4 or any(type(v) is not int for v in roi)
            or min(roi[:2]) < 0 or min(roi[2:]) < 8 or roi[0] + roi[2] > width or roi[1] + roi[3] > height):
        raise ValueError("ROI 越界或小于 8×8 原始像素")


def make_xy_plan(x_min, x_max, y_min, y_max, x_step, y_step, width, height, roi=None):
    check_scan_image(width, height, roi)
    left, right, bottom, top, dx, dy = [xy_units(v) for v in (x_min, x_max, y_min, y_max, x_step, y_step)]
    if left > right or bottom > top or not 0 < dx <= 100000 or not 0 < dy <= 100000:
        raise ValueError("XY 范围须从小到大，步长须为 0.0001–10 mm")
    counts = [(b - a) // step + 1 + ((b - a) % step != 0) for a, b, step in ((left, right, dx), (bottom, top, dy))]
    if counts[0] * counts[1] > MAX_SCAN_POINTS:
        raise ValueError("XY 计划超过 2000 点，请减小范围或增大步长")
    xs = list(range(left, right, dx)) + [right]
    ys = list(range(bottom, top, dy)) + [top]
    targets = []
    for row, y in enumerate(ys):
        for column in (range(len(xs)) if row % 2 == 0 else range(len(xs) - 1, -1, -1)):
            targets.append({"row": row, "column": column, "acquisition_order": len(targets),
                            "x_mm": xs[column] / 10000, "y_mm": y / 10000})
    count = len(targets)
    raw = count * width * height * 3
    return {"scan_kind": "xy", "route": "serpentine", "rows": len(ys), "columns": len(xs),
        "x_min_mm": x_min, "x_max_mm": x_max, "y_min_mm": y_min, "y_max_mm": y_max,
        "x_step_mm": x_step, "y_step_mm": y_step, "targets": targets, "target_count": count,
        "raw_image_bytes": raw, "memory_estimate_bytes": width * height * 3 * 16,
        "disk_estimate_bytes": math.ceil(raw * 1.1) + count * 16384 + 1048576}


def make_xy_job(config, position, camera):
    """预览与扫描共用。重新从原始四角和标定生成几何，禁止沿用旧预览的起点。"""
    data = dict(config)
    corners = data.get("xy_corners")
    field = data.get("field_calibration")
    overlap = data.get("overlap_target", 0.5)
    geometry = None
    if corners is not None or field is not None:
        if (camera.get("width"), camera.get("height"), camera.get("mode")) != (
                data["width"], data["height"], data["mode"]):
            raise ValueError("相机尺寸或图像模式已改变")
        if corners is not None:
            data.update(cal.corner_bounds(corners, cal.point_context(position, camera)))
        if field is not None:
            field = cal.check_field(field, camera, data.get("optical_magnification", ""))
            if data.get("field_confirmed") is not True:
                raise ValueError("请核对相机、倍率和安装方向，并确认标定")
            geometry = cal.field_geometry(field, overlap)
            data["x_step_mm"], data["y_step_mm"] = geometry["step_mm"]
    plan = make_xy_plan(*(data[k] for k in ("x_min_mm", "x_max_mm", "y_min_mm", "y_max_mm",
                        "x_step_mm", "y_step_mm", "width", "height")), data.get("roi"))
    start = position.get("xy_position_mm")
    steps, fractions = {}, {}
    for axis in ("x", "y"):
        key = axis + "_mm"
        coords = sorted({xy_units(p[key]) for p in plan["targets"]})
        steps[axis] = [(b-a)/10000 for a, b in zip(coords, coords[1:])]
        if field:
            fractions[axis] = [cal.overlap_fraction(field, d if axis == "x" else 0, d if axis == "y" else 0)
                               for d in steps[axis]]
    estimate = None
    speeds = position.get("xy_speed_mm_s") or {}
    exposure = data.get("exposure_us")
    if (start and exposure and exposure > 0 and all(speeds.get(a, 0) > 0 for a in "XY")):
        prev = start
        travel = 0
        for p in plan["targets"]:
            travel += max(abs(p[k]-prev[k])/speeds[a] for k, a in (("x_mm","X"), ("y_mm","Y")))
            prev = p
        per_tile = data.get("settle_ms", 200)/1000 + math.ceil(max(200, 2*exposure/1000))/1000 + 3*exposure/1e6
        estimate = {"seconds": travel + plan["target_count"] * per_tile, "travel_s": travel,
                    "per_tile_s": per_tile, "speed_mm_s": dict(speeds), "requested_us": exposure}
    # 按整数指令单位均分到首点的距离，避免浮点累加，末点精确落在目标上。
    segments = []
    if start:
        origin = [xy_units(start[k]) for k in ("x_mm", "y_mm")]
        delta = [xy_units(plan["targets"][0][k])-v for k, v in zip(("x_mm", "y_mm"), origin)]
        count = math.ceil(max(map(abs, delta)) / (MAX_XY_MOVE_MM * 10000))
        # 合法的矩形内起点至多跨 1999 段，超长的矩形外路径不生成运动计划。
        if count <= MAX_SCAN_POINTS:
            for i in range(1, count + 1):
                x, y = [(v + (d * i) // count) / 10000 for v, d in zip(origin, delta)]
                segments.append({"x_mm": x, "y_mm": y})
    plan.update(xy_corners=copy.deepcopy(corners), field_calibration=field, field_geometry=geometry,
                field_of_view_mm=geometry["inner_mm"] if geometry else None,
                optical_magnification=field["magnification"] if field else None,
                overlap_target=overlap, overlap_verified=False, planned_steps_mm=steps,
                planned_overlap=fractions, estimate=estimate, xy_start_mm=copy.deepcopy(start),
                xy_start_context=[position.get(k) for k in (*XY_CONTEXT, "view_context_id")],
                first_segments=segments, xy_start_speed=copy.deepcopy(speeds),
                xy_camera_stream=camera.get("camera_stream_id"), xy_preview_roi=copy.deepcopy(data.get("roi")),
                preview_settle_ms=data.get("settle_ms", 200), preview_tolerance_mm=data.get("xy_tolerance_mm"))
    return plan


def same_xy_route(plan, preview):
    # 自动曝光的实时波动只改变粗估时间。开始时会重新按本轮曝光计算并保存。
    return preview is not None and all(preview.get(k) == v for k, v in plan.items() if k != "estimate")


def check_xy_plan_position(plan, position, connection_id, *, segmented=False):
    xy = position.get("xy_position_mm")
    if (not position.get("xy_ready") or position.get("xy_motion_locked") or not connection_id
            or position.get("xy_connection_id") != connection_id or not isinstance(xy, dict)):
        raise ValueError("XY 未就绪、位置未确认或连接已改变，请重新核对并预览路线")
    if position.get("xy_backend") == "g474":
        profile = position.get("xy_profile") or {}
        if any(not profile.get(f"RS_{axis}", 0) & 0x02 for axis in ("X", "Y")):
            raise ValueError("XY 采集要求 X、Y 双轴使能（AXIS_DISABLED）")
    x, y = xy_units(xy.get("x_mm")), xy_units(xy.get("y_mm"))
    if not (xy_units(plan["x_min_mm"]) <= x <= xy_units(plan["x_max_mm"])
            and xy_units(plan["y_min_mm"]) <= y <= xy_units(plan["y_max_mm"])):
        raise ValueError("当前 XY 须位于人工确认的扫描矩形内，请先手动定位")
    first = plan["targets"][0]
    if not segmented and max(abs(x - xy_units(first["x_mm"])), abs(y - xy_units(first["y_mm"]))) > MAX_XY_MOVE_MM * 10000:
        raise ValueError("到首点超过 10 mm，请先单独分段前往首点")


def check_xy_capture(position, confirmed):
    if (not position.get("xy_ready") or position.get("xy_position_mm") != confirmed.get("xy_position_mm")
            or any(position.get(key) != confirmed.get(key) for key in
                   ("xy_connection_id", "xy_session", "xy_coordinate_id", "view_context_id"))):
        raise ValueError("DONE 后 XY 连接、视野或位置已改变，本点不提交")


def make_fine_source(run, records, interval):
    if interval is None or len(interval) != 2 or any(type(v) not in (int, float) or not math.isfinite(v) for v in interval):
        raise ValueError("请先在当前曲线上选择精扫区间")
    low, high = sorted(interval)
    chosen = [r for r in records if low <= r["target_steps"] <= high]
    targets = [point_target(run, record) for record in chosen]
    direction = run.get("scan_direction")
    if direction not in (-1, 1):
        a, b = run.get("a_steps"), run.get("b_steps")
        direction = (1 if b > a else -1) if type(a) is int and type(b) is int and a != b else 0
    if (len(targets) < 2 or direction not in (-1, 1)
            or any(direction * (b - a) <= 0 for a, b in zip(targets, targets[1:]))):
        raise ValueError("精扫区间至少包含两个按原采集方向排列的不同位置")
    return {"run_id": run["run_id"], "session_id": run.get("session_id"), "interval": [low, high],
            "sample_ids": [r["sample_id"] for r in chosen], "targets": targets, "direction": direction,
            "context": {key: run.get(key) for key in Z_REFERENCE_FIELDS}}


def check_fine_scan(config, position):
    source = config.get("parent_selection")
    if source is None:
        if config.get("parent_run_id") is not None:
            raise ValueError("精扫来源记录不完整")
        return
    if (not isinstance(source, dict) or not source.get("run_id") or config.get("parent_run_id") != source["run_id"]
            or not isinstance(source.get("context"), dict)):
        raise ValueError("精扫来源身份无效")
    targets, ids, direction = source.get("targets", []), source.get("sample_ids", []), source.get("direction")
    if (len(targets) < 2 or len(targets) != len(ids) or len(set(ids)) != len(ids)
            or any(type(v) is not int for v in targets + ids) or direction not in (-1, 1)
            or any(direction * (b - a) <= 0 for a, b in zip(targets, targets[1:]))):
        raise ValueError("精扫来源的采样点无效")
    a, b = config["a_steps"], config["b_steps"]
    if (type(a) is not int or type(b) is not int or direction * (b - a) <= 0
            or not min(targets) <= a <= max(targets) or not min(targets) <= b <= max(targets)):
        raise ValueError("精扫 A/B 须位于来源选区内并保持原方向；独立扫描请先清除来源")
    check_z_target(position, a, source["context"])
    if not position["allowed_z_range"][0] <= b <= position["allowed_z_range"][1]:
        raise ValueError("精扫终点超出当前允许范围")


def make_scan_plan(a, b, interval, width, height, roi=None):
    check_scan_image(width, height, roi)
    if any(type(v) is not int for v in (a, b, interval, width, height)):
        raise ValueError("端点、间隔和图像尺寸必须是整数")
    span = abs(b - a)
    if not 0 < span <= MAX_Z_MOVE_STEPS or not 0 < interval <= MAX_Z_MOVE_STEPS:
        raise ValueError("A/B 不能相同，跨度和间隔须在 1–10000 脉冲内")
    count = span // interval + 1 + (span % interval != 0)
    if count > MAX_SCAN_POINTS or width <= 0 or height <= 0:
        raise ValueError("计划超过 2000 点，或相机尺寸无效")
    direction = 1 if b > a else -1
    targets = list(range(a, b, direction * interval)) + [b]
    raw_bytes = count * width * height * 3
    return {"a_steps": a, "b_steps": b, "interval_steps": interval, "targets": targets,
            "target_count": count, "scan_direction": direction,
            "last_interval_steps": abs(targets[-1] - targets[-2]),
            "raw_image_bytes": raw_bytes, "memory_estimate_bytes": width * height * 3 * 16,
            "disk_estimate_bytes": math.ceil(raw_bytes * 1.1) + count * 16384 + 1048576}


class ScanThread(QThread):
    state_changed = pyqtSignal(str)
    prepared = pyqtSignal(object)
    sample_ready = pyqtSignal(object)
    task_result = pyqtSignal(object)

    def __init__(self, control, camera):
        super().__init__()
        self.control, self.camera = control, camera
        self.config = None
        self.task_kind = "scan"
        self.owner = None
        self.cancelled = threading.Event()
        self.result_lock = threading.RLock()
        self.expected = None
        self.results = queue.Queue(maxsize=1)
        self.control_owned = self.camera_owned = False
        self.pending_timeout = 0
        self.session_dir = None
        self.session_context = None
        self.run_dir = None
        self.emitted_ids = set()
        self.last_motion_result = None
        # DirectConnection 只做有界入队，不把三张原图排进 GUI 的事件队列。
        control.result_ready.connect(self.on_control_result, Qt.DirectConnection)
        camera.camera_result.connect(self.on_camera_result, Qt.DirectConnection)

    def configure(self, config, kind="scan"):
        if kind not in ("scan", "revisit", "xy_scan", "xy_first") or self.isRunning() or self.control_owned or self.camera_owned:
            return False
        self.config = copy.deepcopy(config)
        self.task_kind = kind
        self.owner = None
        self.run_dir = None
        self.emitted_ids.clear()
        self.last_motion_result = None
        self.cancelled.clear()
        return True

    def cancel_task(self):
        self.cancelled.set()
        if self.control_owned:
            self.control.stop_motion()
        if self.camera_owned:
            self.camera.cancel_capture(self.owner)

    def on_control_result(self, result):
        self.accept_result("control", result)

    def on_camera_result(self, result):
        self.accept_result("camera", result)

    def accept_result(self, source, result):
        with self.result_lock:
            if self.expected != (source, result.get("request_id")):
                return
            if result.get("owner") != self.owner and not (source == "control" and result.get("command") == "snapshot"):
                return
            if result.get("kind") == "capture" and result.get("run_id") != self.owner:
                return
            try:
                self.results.put_nowait(result)
            except queue.Full:
                pass  # 重复回调不能增加在途结果数量

    def request(self, source, submit, timeout, cleanup=False):
        if self.cancelled.is_set() and not cleanup:
            raise InterruptedError("任务已取消")
        request_id = uuid.uuid4().hex
        with self.result_lock:
            self.expected = (source, request_id)
            while not self.results.empty():
                self.results.get_nowait()
        self.pending_timeout = timeout
        try:
            if not submit(request_id):
                raise RuntimeError("设备拒绝请求，可能仍在忙或已被其他任务持有")
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    result = self.results.get(timeout=0.03)
                except queue.Empty:
                    device = self.control if source == "control" else self.camera
                    if not device.running:
                        raise RuntimeError("控制器或相机线程已退出")
                    continue
                cancelled = not cleanup and (self.cancelled.is_set() or result["status"] == "cancelled")
                motion_result = source == "control" and result.get("command") in ("xy_to", "z_to")
                if motion_result and (cancelled or result["status"] != "completed"):
                    self.last_motion_result = {key: result.get(key) for key in
                        ("request_id", "wire_request_id", "stop_request_id", "wire_status", "wire_error_code",
                         "stop_error_code", "status", "error", "target_xy_mm", "xy_start_mm", "xy_readback_mm",
                         "xy_readback_source", "xy_error_code", "xy_diagnostic_error", "motion_outcome_unknown",
                         "write_uncertain", "stop_confirmed", "resync_status", "stop_error",
                         "emitted_steps", "count_exact", "z_report")}
                if cancelled and not (motion_result and result["status"] == "error"):
                    raise InterruptedError("任务已取消")
                if result["status"] != "completed":
                    raise RuntimeError(result.get("error") or "设备没有返回有效完成结果")
                return result
            raise TimeoutError("等待设备的结构化结果超时，未发送下一步")
        finally:
            with self.result_lock:
                self.expected = None
                while not self.results.empty():
                    self.results.get_nowait()

    def change_state(self, state):
        self.state_changed.emit(state)
        if self.cancelled.is_set():
            raise InterruptedError("扫描已取消")

    def publish_sample(self, record, frame):
        """只发布已提交点；缩略图缓存失败不改变原图和索引的事实。"""
        scale = min(160 / frame.shape[1], 120 / frame.shape[0], 1)
        thumbnail = cv.resize(frame, (max(1, round(frame.shape[1] * scale)), max(1, round(frame.shape[0] * scale))))
        try:
            write_image(self.run_dir / "thumbs" / f"s{record['sample_id']:06d}.jpg", thumbnail)
        except (OSError, ValueError, cv.error):
            pass
        self.sample_ready.emit({"run_id": self.owner, "record": record, "thumbnail": thumbnail,
                                "image_path": str(self.run_dir / record["image_path"])})
        self.emitted_ids.add(record["sample_id"])

    def run(self):
        if self.task_kind in ("revisit", "xy_first"):
            self.run_positioning()
            return
        status, error, cleanup_error, committed = "failed", None, None, 0
        xy_scan = self.task_kind == "xy_scan"
        run = None
        try:
            self.change_state("PREPARING")
            config = copy.deepcopy(self.config)
            position = config["position"]
            if xy_scan:
                check_xy_focus(config.get("focus_source"), position, config.get("sample_name", ""))
            else:
                check_fine_scan(config, position)
            if config.get("approach_steps", 0) != 0:
                raise ValueError("同向接近尚未启用，请使用 0 脉冲")
            if xy_scan:
                plan = make_xy_job(config, position, config.get("xy_camera", {}))
                if "targets" in config and any(config.get(k) != v for k, v in plan.items()):
                    raise ValueError("预览后路线或起点已改变，请重新确认")
                if plan["xy_corners"] is not None or plan["field_calibration"] is not None:
                    if "targets" not in config:
                        raise ValueError("请核对当前四角和标定生成的路线")
                tolerance = config.get("xy_tolerance_mm")
                if (type(tolerance) not in (int, float) or not math.isfinite(tolerance)
                        or not 0 <= tolerance <= 1 or not config.get("range_confirmed")):
                    raise ValueError("请明确输入 XY 位置容差（0–1 mm）并确认区域和路径可用")
                check_xy_plan_position(plan, position, position.get("xy_connection_id"))
            else:
                plan = make_scan_plan(config["a_steps"], config["b_steps"], config["interval_steps"],
                                      config["width"], config["height"], config.get("roi"))
            settle_ms = config.get("settle_ms", 200)
            if type(settle_ms) is not int or not 0 <= settle_ms <= 60000:
                raise ValueError("停稳等待须为 0–60000 ms")
            output = Path(config["output_dir"]).expanduser().resolve()
            output.mkdir(parents=True, exist_ok=True)
            missing, budget = disk_budget(output, plan["disk_estimate_bytes"])
            if missing:
                raise OSError(budget + "，未开始扫描")
            context = (str(output), config.get("sample_name", ""), position["connection_id"],
                       position["z_reference_id"], position["view_context_id"])
            if self.session_context != context or self.session_dir is None:
                self.session_dir = create_session(output, config.get("sample_name", ""))
                self.session_context = context
            metadata = {key: value for key, value in config.items() if key not in ("position", "output_dir", "freshness_profile")}
            metadata.update({key: value for key, value in position.items()
                             if key not in ("marks", "motion_busy", "state_monotonic_ns", "control_owner")})
            metadata.update(plan, scan_kind="xy" if xy_scan else "z", focus_algorithm="Tenengrad", algorithm_version="sobel3_mean_v1",
                focus_parameters={"ksize": 3, "scale": 1, "border": "BORDER_REFLECT_101", "threshold": None},
                candidate_count=3, representative_rule="median_score_then_capture_order",
                quality_policy="not_assessed", approach_steps=0, error=None,
                exposure_requested_us=config["exposure_us"], exposure_readback_us=None,
                gain_readback_percent=None, ae_enabled=None, xy_position_mm=position.get("xy_position_mm"),
                xy_read_time=position.get("xy_read_time"), xy_source=position.get("xy_source"))
            self.run_dir = create_run(self.session_dir, metadata)
            run = json.loads((self.run_dir / "run.json").read_text(encoding="utf-8"))
            self.owner = run["run_id"]
            if not self.control.acquire_control(self.owner):
                raise RuntimeError("运动设备忙，无法取得扫描控制权")
            self.control_owned = True
            snapshot = self.request("control", self.control.request_position, 2)["position"]
            if xy_scan:
                check_xy_focus(config.get("focus_source"), snapshot)
                check_xy_plan_position(plan, snapshot, position["xy_connection_id"])
                if not same_xy_route(make_xy_job(config, snapshot, config.get("xy_camera", {})), plan):
                    raise ValueError("XY 起点或路线已改变，请重新确认路径")
            else:
                check_fine_scan(config, snapshot)
            if (not snapshot["z_position_valid"] or not snapshot["z_reference_confirmed"]
                    or any(snapshot[key] != position[key] for key in ("connection_id", "z_reference_id", "view_context_id",
                        "pulses_per_rev", "lead_mm", "gear_ratio", "full_steps_per_rev"))):
                raise ValueError("Z 参考或视野已改变，请重新确认扫描范围")
            allowed = snapshot["allowed_z_range"]
            if not xy_scan and (allowed is None or any(not allowed[0] <= value <= allowed[1]
                                      for value in (snapshot["z_command_steps"], plan["a_steps"], plan["b_steps"]))):
                raise ValueError("当前位置、A 或 B 超出已手动确认的允许范围")
            if not xy_scan and abs(snapshot["z_command_steps"] - plan["a_steps"]) > MAX_Z_MOVE_STEPS:
                raise ValueError("返回起点超过单次 10000 脉冲上限")
            if self.camera.recording or self.camera.auto_capture:
                raise ValueError("请先结束录像或自动截图，再开始 Z 扫描")
            # 只重试取得空闲控制权，不重发设置或运动。
            acquire_deadline = time.monotonic() + 0.7
            while not self.camera.acquire_capture(self.owner):
                if self.cancelled.wait(0.02):
                    raise InterruptedError("扫描已取消")
                if time.monotonic() >= acquire_deadline:
                    raise RuntimeError("相机仍有未完成的手动任务，请稍后再试")
            self.camera_owned = True
            camera_config = {"exposure_us": config["exposure_us"], "gain_percent": config["gain_percent"],
                             "capture_policy": "continuous_auto", "formal": True}
            settings = self.request("camera", lambda req: self.camera.request_camera_settings(camera_config, req, self.owner), 5)
            diagnostic = settings["diagnostic"]
            if (diagnostic["width"], diagnostic["height"]) != (config["width"], config["height"]):
                raise ValueError("相机尺寸已改变，请重新生成扫描计划")
            readback = settings["readback"]
            capture_info = settings.get("capture_info") or {}
            if (capture_info.get("policy") != "continuous_auto"
                    or capture_info.get("freshness_method") != "continuous_unverified"
                    or capture_info.get("freshness_verified") is not False
                    or type(capture_info.get("fresh_guard_ms")) is not int
                    or not 200 <= capture_info["fresh_guard_ms"] <= 60000
                    or type(capture_info.get("timeout_seconds")) not in (int, float)
                    or not math.isfinite(capture_info["timeout_seconds"])
                    or not 0 < capture_info["timeout_seconds"] <= 600):
                raise ValueError("相机未确认自动取帧策略及等待期限，未发送运动")
            run.update(camera_id=diagnostic["camera_id"], camera_model=diagnostic.get("camera_model"),
                position_source=position.get("position_source", "acknowledged_command_steps"),
                z_position_source=position.get("position_source", "acknowledged_command_steps"),
                z_backend=position.get("z_backend", "uno"),
                sdk_version=diagnostic["sdk_version"], camera_stream_id=diagnostic["camera_stream_id"],
                pixel_format=diagnostic["pixel_format"], camera_diagnostic=diagnostic,
                exposure_readback_us=readback["real_exposure_us"], gain_readback_percent=readback["gain_percent"],
                ae_enabled=readback["ae_enabled"], camera_settings=readback,
                capture_policy="continuous_auto", freshness_method="continuous_unverified", freshness_verified=False,
                fresh_guard_ms=capture_info["fresh_guard_ms"], fresh_guard_source="exposure_estimate",
                fresh_guard_rule="max(200 ms, 2 * actual exposure ms)",
                allowed_min_steps=allowed[0] if allowed else None, allowed_max_steps=allowed[1] if allowed else None,
                started_at=datetime.now(timezone.utc).isoformat(), status="running")
            if xy_scan:
                run.update(fixed_z_steps=snapshot["z_command_steps"], xy_tolerance_calibrated=False,
                    xy_settle_calibrated=False, position_source="asi_xy_readback_with_fixed_z_command")
                if config.get("xy_camera") and make_xy_job(config, snapshot, diagnostic) != plan:
                    raise ValueError("相机、标定或取点环境已改变，未开始运动")
                check_xy_focus(config["focus_source"], self.control.position_snapshot())
                previous_xy = snapshot
            write_json(self.run_dir / "run.json", run)
            self.prepared.emit({"run": copy.deepcopy(run), "run_dir": str(self.run_dir)})
            current = snapshot["z_command_steps"]
            capture_timeout = capture_info["timeout_seconds"] + 2
            last_host_frame_id = -1
            for sample_id, target in enumerate(plan["targets"]):
                self.change_state("MOVING")
                if not xy_scan:
                    distance = abs(target - current)
                    motion_timeout = 4 + distance / 1000 + math.ceil(distance / Z_CHUNK_STEPS)
                if xy_scan:
                    check_xy_focus(config["focus_source"], self.control.position_snapshot())
                    run["failed_point"] = {**target, "sample_id": sample_id, "status": "position_unconfirmed"}
                    moved, deviation = self.move_xy_checked(target, previous_xy, tolerance, run["failed_point"])
                    previous_xy = moved["position"]
                    xy_readback = moved["xy_readback_mm"]
                    run["failed_point"]["status"] = "capture_not_committed"
                elif config.get("parent_selection"):
                    moved = self.request("control", lambda req: self.control.request_z_move(target, req, self.owner, position), motion_timeout)
                else:
                    moved = self.request("control", lambda req: self.control.request_z_move(target, req, self.owner), motion_timeout)
                point_position = moved["position"]
                if not xy_scan:
                    check_z_target(point_position, reference=position)
                z_target = position["z_command_steps"] if xy_scan else target
                if (not point_position["z_position_valid"] or point_position["z_command_steps"] != z_target
                        or point_position["z_reference_id"] != position["z_reference_id"]):
                    raise RuntimeError("运动完成结果的位置或参考不匹配")
                current = z_target
                self.change_state("SETTLING")
                if self.cancelled.wait(settle_ms / 1000):
                    raise InterruptedError("停稳等待期间取消")
                settled = time.monotonic_ns()
                if xy_scan:
                    check_xy_focus(config["focus_source"], self.control.position_snapshot())
                    check_xy_capture(self.control.position_snapshot(), point_position)
                self.change_state("CAPTURING")
                captured = self.request("camera", lambda req: self.camera.request_capture(req, self.owner, sample_id, self.owner), capture_timeout)
                packets = captured.get("frames", [])
                if (captured.get("sample_id") != sample_id or len(packets) != 3
                        or captured.get("freshness_method") != run["freshness_method"]
                        or captured.get("freshness_verified") is not False
                        or captured.get("settings") != readback):
                    raise RuntimeError("采集结果的点身份或三帧状态不匹配")
                self.change_state("PROCESSING")
                scores, candidates, identities = [], [], set()
                sequences, timestamps = set(), set()
                for packet in packets:
                    info, frame = packet["metadata"], packet["frame"]
                    identity = (info["camera_stream_id"], info["host_frame_id"])
                    seq, timestamp = info.get("camera_seq"), info.get("camera_timestamp_us")
                    if (identity in identities or info["camera_stream_id"] != run["camera_stream_id"]
                            or info.get("run_id") != self.owner or info.get("sample_id") != sample_id
                            or info.get("request_id") != captured["request_id"]
                            or type(info["host_frame_id"]) is not int or info["host_frame_id"] <= last_host_frame_id
                            or info.get("host_received_monotonic_ns", 0) < settled
                            or info.get("freshness_method") != run["freshness_method"]
                            or info.get("freshness_verified") is not False
                            or info.get("fresh_guard_ms") != run["fresh_guard_ms"]
                            or (seq is None and timestamp is None)
                            or (seq is not None and seq in sequences) or (timestamp is not None and timestamp in timestamps)
                            or frame.shape != (config["height"], config["width"], 3)):
                        raise RuntimeError("候选帧的身份、流或尺寸不匹配")
                    identities.add(identity)
                    last_host_frame_id = info["host_frame_id"]
                    if seq is not None:
                        sequences.add(seq)
                    if timestamp is not None:
                        timestamps.add(timestamp)
                    score = tenengrad(frame, config.get("roi"))
                    scores.append(score)
                    candidates.append({**info, "score": score})
                index = sorted(range(3), key=lambda i: (scores[i], i))[1]
                record = {"run_id": self.owner, "sample_id": sample_id, "request_id": captured["request_id"],
                    "z_reference_id": position["z_reference_id"], "target_steps": z_target,
                    "acknowledged_steps": current, "position_source": position.get("position_source", "acknowledged_command_steps"),
                    "z_position_source": position.get("position_source", "acknowledged_command_steps"),
                    "z_backend": position.get("z_backend", "uno"),
                    "z_motion_request_id": moved.get("wire_request_id"),
                    "z_motion_report": moved.get("z_report"),
                    "estimated_z_um": z_target * position["lead_mm"] * 1000 / position["pulses_per_rev"] / position["gear_ratio"],
                    "motion_finished_monotonic_ns": moved["finished_monotonic_ns"],
                    "settled_monotonic_ns": settled, "roi": config.get("roi"),
                    "representative_index": index, "focus_score": scores[index], "candidates": candidates,
                    "candidate_images_saved": False, "score_min": min(scores), "score_max": max(scores),
                    "score_median": scores[index], "score_span": max(scores) - min(scores),
                    "quality_status": "not_assessed", "freshness_method": captured["freshness_method"],
                    "freshness_verified": False, "fresh_guard_ms": run["fresh_guard_ms"],
                    "fresh_guard_source": "exposure_estimate"}
                if xy_scan:
                    latest = self.request("control", self.control.request_position, 2)["position"]
                    check_xy_focus(config["focus_source"], latest)
                    check_xy_capture(latest, point_position)
                    record.update(scan_kind="xy", row=target["row"], column=target["column"],
                        acquisition_order=target["acquisition_order"],
                        xy_target_mm={key: target[key] for key in ("x_mm", "y_mm")}, xy_readback_mm=xy_readback,
                        xy_deviation_mm=deviation, xy_tolerance_mm=tolerance, xy_position_status="within_tolerance",
                        motion_request_id=moved.get("wire_request_id"), xy_connection_id=position["xy_connection_id"],
                        xy_source=position["xy_source"], xy_read_time=point_position.get("xy_read_time"),
                        position_source="asi_xy_readback_with_fixed_z_command")
                else:
                    check_z_target(self.control.position_snapshot(), z_target, position)
                self.change_state("SAVING")
                record = commit_sample(self.run_dir, packets[index]["frame"], record)
                committed += 1
                run.pop("failed_point", None)
                run["committed_count"] = committed
                self.publish_sample(record, packets[index]["frame"])
                del packets, captured, packet, frame
                if self.cancelled.is_set():
                    raise InterruptedError("本点已保存，后续扫描已取消")
            status = "completed"
        except InterruptedError as exception:
            status, error = "cancelled", str(exception)
        except Exception as exception:
            status, error = "failed", str(exception)
        finally:
            self.cancel_task()
            # 未决请求收尾前不能释放控制权，也不能让窗口销毁仍在运行的设备线程。
            deadline = time.monotonic() + max(5, self.pending_timeout + 2)
            while ((self.control_owned and self.control.busy)
                   or (self.camera_owned and self.camera.camera_busy)) and time.monotonic() < deadline:
                time.sleep(0.02)
            if run is not None:
                if not xy_scan and self.last_motion_result:
                    run["motion_failure"] = self.last_motion_result
                if xy_scan and run.get("failed_point") is not None:
                    run["failed_point"]["error"] = error
                    if self.last_motion_result:
                        fault = self.last_motion_result
                        run["failed_point"].update(motion_result=fault, control_request_id=fault["request_id"],
                                                   motion_request_id=fault["wire_request_id"])
                        if fault["xy_readback_mm"] is not None:
                            run["failed_point"].update(xy_readback_mm=fault["xy_readback_mm"],
                                                       xy_readback_source=fault["xy_readback_source"])
                # JSONL 可能已提交而 run.json 更新失败；最终计数只认完整行。
                try:
                    recovered, records, issues = read_run(self.run_dir, verify_images=False)
                    committed = recovered["committed_count"]
                    if issues:
                        status, error = "failed", error or "；".join(issues)
                    # 索引已落盘但 Run 计数更新失败时，仍展示该已提交点，然后报告失败。
                    for record in records:
                        if record["sample_id"] not in self.emitted_ids:
                            frame = cv.imdecode(np.fromfile(self.run_dir / record["image_path"], dtype=np.uint8), cv.IMREAD_COLOR)
                            if frame is None:
                                raise OSError("已提交点的原图无法恢复")
                            self.publish_sample(record, frame)
                    run.update(status=status, committed_count=committed, error=error,
                               cleanup_error=cleanup_error, ended_at=datetime.now(timezone.utc).isoformat())
                    write_json(self.run_dir / "run.json", run)
                except Exception as exception:
                    status = "failed"
                    error = (error or "") + f"；保存收尾信息失败：{exception}"
            # 完成最后的文件收尾后才解锁，保存阶段也不能插入其他任务。
            cleanup_errors = []
            if self.camera_owned:
                try:
                    if not self.camera.running and not self.camera.camera_busy:
                        self.camera_owned = False
                    else:
                        self.request("camera", lambda req: self.camera.release_capture(self.owner, req), 3, cleanup=True)
                        self.camera_owned = False
                except Exception as exception:
                    cleanup_errors.append(str(exception))
            if self.control_owned:
                try:
                    if not self.control.release_control(self.owner):
                        raise RuntimeError("运动尚未结束，控制权保持锁定")
                    self.control_owned = False
                except Exception as exception:
                    cleanup_errors.append(str(exception))
            if cleanup_errors:
                cleanup_error = "；".join(cleanup_errors)
                status = "failed"
                if run is not None:
                    try:
                        run.update(status=status, error=error, cleanup_error=cleanup_error)
                        write_json(self.run_dir / "run.json", run)
                    except Exception as exception:
                        error = (error or "") + f"；收尾状态保存失败：{exception}"
            self.state_changed.emit(status.upper())
            self.task_result.emit({"run_id": self.owner, "status": status, "error": error,
                "scan_kind": "xy" if xy_scan else "z", "failed_point": run.get("failed_point") if run else None,
                "cleanup_error": cleanup_error, "committed_count": committed,
                "run_dir": str(self.run_dir) if self.run_dir else None})

    def move_xy_checked(self, target, previous, tolerance, progress):
        """首点分段和蛇形逐点共用。Control 还会在写运动前实读核对上一段终点。"""
        current = self.control.position_snapshot()
        check_xy_capture(current, previous)
        if current["control_owner"] != self.owner or current.get("xy_motion_locked"):
            raise RuntimeError("XY 控制权或可动状态已改变")
        speeds = current["xy_speed_mm_s"]
        distance = [abs(target[k] - current["xy_position_mm"][k]) for k in ("x_mm", "y_mm")]
        if max(distance) > MAX_XY_MOVE_MM + 1e-9:
            raise ValueError("从实际回读位置到下一目标超过单轴 10 mm，已停止")
        travel = max(d / speeds[a] for a, d in zip("XY", distance))
        timeout = max(10, 1.5 * travel + 2)
        if timeout > 600:
            raise ValueError("预计 XY 移动超过 600 秒，请减小步长或提高速度")
        moved = self.request("control", lambda req: self.control.request_xy_move(
            target["x_mm"], target["y_mm"], req, self.owner, previous), timeout + 16)
        xy = moved.get("xy_readback_mm")
        position = moved["position"]
        progress.update(xy_readback_mm=xy, xy_readback_source=moved.get("xy_readback_source"),
                        control_request_id=moved["request_id"], motion_request_id=moved.get("wire_request_id"))
        if (moved.get("command") != "xy_to" or moved.get("wire_status") != "DONE"
                or not moved.get("wire_request_id") or not isinstance(xy, dict)
                or moved.get("target_xy_mm") != {key: target[key] for key in ("x_mm", "y_mm")}
                or not position.get("xy_ready") or position.get("xy_position_mm") != xy
                or any(position.get(k) != previous.get(k) for k in XY_CONTEXT)):
            raise RuntimeError("XY 未返回匹配的 DONE 和双轴回读")
        for key in ("x_mm", "y_mm"):
            xy_units(xy.get(key))
        deviation = {key: xy[key] - target[key] for key in ("x_mm", "y_mm")}
        if any(abs(delta) > tolerance + 1e-10 for delta in deviation.values()):
            progress.update(status="out_of_tolerance", xy_deviation_mm=deviation)
            raise RuntimeError("XY 回读超出本轮位置容差，停在此点等待复核")
        return moved, deviation

    def move_to_first(self, config, position, progress):
        if self.camera.recording or self.camera.auto_capture:
            raise ValueError("请先结束录像或自动截图，再前往首点")
        tolerance = config.get("xy_tolerance_mm")
        if (config.get("first_confirmed") is not True or type(tolerance) not in (int, float)
                or not math.isfinite(tolerance) or not 0 <= tolerance <= 1):
            raise ValueError("请确认分段路径和容差")
        plan = make_xy_job(config, position, config["xy_camera"])
        if not same_xy_route(plan, config) or not plan["first_segments"]:
            raise ValueError("分段路线或起点已改变，或已经在首点，请重新核对")
        for i, target in enumerate(plan["first_segments"]):
            check_xy_plan_position(plan, position, config["position"]["xy_connection_id"], segmented=True)
            self.change_state("MOVING")
            segment = {"segment": i+1, **target, "status": "position_unconfirmed"}
            progress.append(segment)
            moved, deviation = self.move_xy_checked(target, position, tolerance, segment)
            position = moved["position"]
            check_xy_plan_position(plan, position, config["position"]["xy_connection_id"], segmented=True)
            segment.update(status="completed", xy_deviation_mm=deviation)
        check_xy_capture(self.control.position_snapshot(), position)

    def run_positioning(self):
        """单独前往 XY 首点或定位一个 Z 高度。全程独占运动，不接管相机、不创建 Run。"""
        status, error, cleanup_error = "failed", None, None
        config = self.config
        target = candidate = None
        progress = []
        self.owner = self.task_kind + "_" + uuid.uuid4().hex
        try:
            self.change_state("PREPARING")
            if not self.control.acquire_control(self.owner):
                raise RuntimeError("运动设备忙，无法取得定位控制权")
            self.control_owned = True
            position = self.request("control", self.control.request_position, 2)["position"]
            if self.task_kind == "xy_first":
                self.move_to_first(config, position, progress)
            else:
                start = config["position"]
                source, record = config.get("source_run"), config.get("record")
                sample = config.get("sample_name", "")
                if config.get("height_kind") == "input":
                    target = config["target_steps"]
                    if type(target) is not int:
                        raise ValueError("Z 目标须为整数脉冲")
                    reference = start
                elif config.get("height_kind") == "scan":
                    target = height_target(source, record, position, sample)
                    # 只复用老图的高度。从点击开始锁住当前视野，直到回位结束。
                    reference = start
                else:
                    target = point_target(source, record)
                    reference = source
                settle_ms = config.get("settle_ms", 200)
                if type(settle_ms) is not int or not 0 <= settle_ms <= 60000:
                    raise ValueError("停稳等待须为 0–60000 ms")
                if config.get("approach_steps", 0) != 0:
                    raise ValueError("同向接近尚未启用，请使用直接回位")
                check_z_target(start, target, reference)
                check_z_target(position, target, reference)
                check_z_target(position, target, start)
                if (not position.get("z_motion_ready", True) or any(start.get(k) != position.get(k)
                        for k in (*XY_CONTEXT, "z_command_steps", "z_motion_index", "allowed_z_range"))):
                    raise ValueError("出发状态或参考范围已改变，请重新核对")
                self.change_state("MOVING")
                distance = abs(target - position["z_command_steps"])
                timeout = 4 + distance / 1000 + math.ceil(distance / Z_CHUNK_STEPS)
                moved = self.request("control", lambda req: self.control.request_z_move(
                    target, req, self.owner, reference), timeout)
                check_z_target(moved["position"], target, reference)
                if (moved.get("command") != "z_to" or moved.get("target_steps") != target
                        or moved["position"]["z_command_steps"] != target):
                    raise RuntimeError("回位完成结果的位置不匹配")
                self.change_state("SETTLING")
                if self.cancelled.wait(settle_ms / 1000):
                    raise InterruptedError("回位停稳等待期间取消")
                position = self.request("control", self.control.request_position, 2)["position"]
                check_z_target(position, target, reference)
                if position["z_command_steps"] != target or any(start.get(k) != position.get(k) for k in XY_CONTEXT):
                    raise RuntimeError("回位停稳期间位置或连接发生变化")
                if config.get("height_kind") in ("input", "scan"):
                    candidate = make_xy_focus(position, sample, run=source, record=record, target=target)
            if self.cancelled.is_set():
                raise InterruptedError("定位已取消")
            status = "completed"
        except InterruptedError as exception:
            status, error = "cancelled", str(exception)
        except Exception as exception:
            status, error = "failed", str(exception)
        finally:
            if self.control_owned and self.control.busy:
                self.cancel_task()
            deadline = time.monotonic() + max(5, self.pending_timeout + 2)
            while self.control_owned and self.control.busy and time.monotonic() < deadline:
                time.sleep(0.02)
            if self.control_owned:
                try:
                    if not self.control.release_control(self.owner):
                        raise RuntimeError("运动尚未结束，定位控制权保持锁定")
                    self.control_owned = False
                except Exception as exception:
                    status, cleanup_error = "failed", str(exception)
            self.state_changed.emit(status.upper())
            self.task_result.emit({"kind": self.task_kind, "run_id": self.owner, "status": status,
                "segments": progress, "motion_failure": self.last_motion_result,
                "focus_candidate": candidate if status == "completed" else None,
                "source_run_id": config.get("source_run", {}).get("run_id"),
                "sample_id": config.get("record", {}).get("sample_id"), "target_steps": target,
                "position": self.control.position_snapshot(), "approach_steps": 0,
                "error": error, "cleanup_error": cleanup_error, "committed_count": 0, "run_dir": None})
