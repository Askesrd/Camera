"""Z/XY 计划、准备条件和位置核对。输入为普通字典，不依赖窗口或工作线程。"""
import copy
import math
import shutil
from pathlib import Path

import Calibration as cal
from Control import MAX_XY_MOVE_MM, MAX_Z_MOVE_STEPS, Z_REFERENCE_FIELDS, check_z_target, xy_units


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


def xy_path_status(plan, position):
    """只判断到首点的路径。分别返回能否单独前往、能否随采集前往和原因。"""
    first_ok = False
    try:
        check_xy_plan_position(plan, position, position.get("xy_connection_id"), segmented=True)
        first_ok = bool(plan["first_segments"])
        check_xy_plan_position(plan, position, position["xy_connection_id"])
        return first_ok, True, "首点在单段范围内，可随采集前往" if first_ok else "当前已在首点"
    except (ValueError, TypeError, KeyError) as error:
        return first_ok, False, str(error)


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


def make_z_job(config, position):
    plan = make_scan_plan(config["a_steps"], config["b_steps"], config["interval_steps"],
                          config["width"], config["height"], config.get("roi"))
    check_fine_scan(config, position)
    return plan


def check_z_range(plan, position):
    allowed = position["allowed_z_range"]
    if allowed is None or any(not allowed[0] <= value <= allowed[1]
                              for value in (position["z_command_steps"], plan["a_steps"], plan["b_steps"])):
        raise ValueError("当前位置、A 或 B 超出已手动确认的允许范围")
    if abs(position["z_command_steps"] - plan["a_steps"]) > MAX_Z_MOVE_STEPS:
        raise ValueError("返回起点超过单次 10000 脉冲上限")


def scan_blocker(position, *, busy, camera_ready, z_ready, plan=None):
    """返回第一个阻塞原因。只供操作前提示，取得控制权后须用新回读复核。"""
    if busy or position.get("motion_busy") or position.get("control_owner", "manual") != "manual":
        return "当前设备忙，未发送运动"
    if not camera_ready:
        return "等待相机曝光和增益就绪"
    if not z_ready or not position.get("z_position_valid") or not position.get("z_reference_confirmed"):
        return "请先核对 Z 连接和软件参考"
    if plan is not None:
        try:
            check_z_range(plan, position)
        except ValueError as error:
            return str(error)
    return ""


def check_paused_position(config, position, last, xy_scan):
    """以最后提交点为准。XY 蛇形移动会合法改变视野，不能拿首点视野比较。"""
    if (not position.get("z_position_valid") or not position.get("z_reference_confirmed")
            or position.get("z_reference_id") != last.get("z_reference_id")):
        raise ValueError("暂停期间 Z 参考失效或已更换，请重新核对参考")
    previous, current = last.get("xy_position_mm"), position.get("xy_position_mm")
    if previous != current:
        if not previous or not current:
            raise ValueError("暂停后 XY 位置无法确认，请重新读取双轴坐标")
        source = position.get("xy_source") or "位置回读"
        raise ValueError(f"暂停后 XY 变化（{source}，mm）"
                         f"({previous['x_mm']:.4f}, {previous['y_mm']:.4f}) → "
                         f"({current['x_mm']:.4f}, {current['y_mm']:.4f})，已停止")
    check_z_target(position, reference=last)
    if (not position.get("z_motion_ready", True) or position.get("motion_busy")
            or type(position.get("z_command_steps")) is not int
            or any(position.get(k) != last.get(k) for k in
                   ("z_motion_index", "z_command_steps", "allowed_z_range", *XY_CONTEXT))):
        raise ValueError("暂停期间位置、连接、允许范围或运动就绪状态改变")
    if xy_scan or last.get("xy_ready"):
        check_xy_capture(position, last)
        if not position.get("xy_position_mm") or position.get("xy_profile") != last.get("xy_profile"):
            raise ValueError("暂停后 XY 位置未确认或参数已改变")
    if xy_scan:
        check_xy_focus(config["focus_source"], position, config.get("sample_name", ""))
    else:
        check_fine_scan(config, position)
        check_z_range(config, position)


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
