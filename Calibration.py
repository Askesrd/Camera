"""人工标定和台轴几何。像素坐标原点为左上像素中心，平台坐标用 ASI 回读毫米。"""
import copy
import json
import math
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from ASI import xy_units, XY_UNITS_PER_MM, MAX_XY_MOVE_MM


def image_mode(camera):
    mode = {k: camera.get(k) for k in ("camera_id", "camera_model", "mode", "width", "height", "pixel_format")}
    if (any(not isinstance(mode[k], str) or not mode[k].strip() for k in ("camera_id", "camera_model", "pixel_format"))
            or type(mode["mode"]) is not int or mode["mode"] < 0
            or any(type(mode[k]) is not int or mode[k] < 8 for k in ("width", "height"))):
        raise ValueError("相机身份、模式或图像尺寸不完整")
    return mode


def point_context(position, camera):
    """取点可跨正常 XY 移动。串口重连、坐标系失效、相机重开则必须重取。"""
    context = {k: position.get(k) for k in ("xy_backend", "xy_connection_id", "xy_session", "xy_coordinate_id")}
    context.update(camera_stream_id=camera.get("camera_stream_id"), image_mode=image_mode(camera))
    if (not context["camera_stream_id"] or not context["xy_connection_id"] or not context["xy_coordinate_id"]
            or context["xy_backend"] not in ("asi", "g474")
            or (context["xy_backend"] == "g474" and not context["xy_session"])):
        raise ValueError("相机流或 XY 连接身份不完整")
    return context


def sights(mode, rect=None):
    """不指定有效区时四次取样共用预览中心。标定时按左上、右上、右下、左下、中心。"""
    width, height = mode["width"], mode["height"]
    if rect is None:
        return [[(width - 1) / 2, (height - 1) / 2] for _ in range(4)]
    if len(rect) != 4 or any(type(n) is not int for n in rect):
        raise ValueError("有效区须为整数像素矩形")
    x, y, w, h = rect
    if min(x, y) < 0 or min(w, h) < 8 or x+w > width or y+h > height:
        raise ValueError("有效区越界或不足 8×8 像素")
    r, b = x+w-1, y+h-1
    return [[x, y], [r, y], [r, b], [x, b], [(x+r)/2, (y+b)/2]]


def begin_point(position, camera, rect, slot):
    context = point_context(position, camera)
    if type(slot) is not int or not 0 <= slot < (4 if rect is None else 5):
        raise ValueError("准星编号无效")
    if (position.get("control_owner") != "manual" or position.get("motion_busy")
            or not position.get("xy_can_query") or position.get("xy_motion_locked")):
        raise ValueError("请在手动空闲、XY 可用时取点")
    return {"request_id": uuid.uuid4().hex, "requested_ns": time.monotonic_ns(),
            "context": context, "view_context_id": position["view_context_id"],
            "slot": slot, "pixel": sights(context["image_mode"], rect)[slot]}


def finish_point(pending, result, current, camera):
    """必须来自点击后本号 position 的成对回读。snapshot 只是缓存，不能取点。"""
    p = result.get("position") or {}
    read = p.get("xy_read_time")
    xy = result.get("xy_readback_mm")
    if (result.get("status") != "completed" or result.get("command") != "position"
            or result.get("owner") != "manual" or result.get("request_id") != pending["request_id"]):
        raise ValueError(result.get("error") or "本次坐标查询未成功")
    if p.get("xy_backend") == "g474":
        wire = result.get("position_request_id")
        if not isinstance(wire, str) or not wire.startswith(str(p.get("xy_session")) + "."):
            raise ValueError("缺少本次会话的坐标查询号")
    now = time.monotonic_ns()
    if (not isinstance(xy, dict) or type(read) is not int or type(result.get("finished_monotonic_ns")) is not int
            or not pending["requested_ns"] < read <= result["finished_monotonic_ns"] <= now
            or now - read > 2_000_000_000):
        raise ValueError("回读缺失或过期，请重新取点")
    for pos in (p, current):
        if (not pos.get("xy_ready") or not pos.get("xy_can_query") or pos.get("xy_motion_locked")
                or pos.get("motion_busy") or pos.get("control_owner") != "manual"
                or pos.get("xy_read_time") != read or xy != pos.get("xy_position_mm")
                or pending["view_context_id"] != pos.get("view_context_id")
                or pending["context"] != point_context(pos, camera)):
            raise ValueError("连接、视野或位置已改变，未记录")
    for axis in ("x_mm", "y_mm"):
        xy_units(xy.get(axis))
    return {**copy.deepcopy(pending), "xy_mm": dict(xy), "read_ns": read, "source": p["xy_source"],
            "wire_request_id": result.get("position_request_id"), "recorded_at": datetime.now(timezone.utc).isoformat()}


def check_points(records, context, pixels):
    if not isinstance(records, list) or len(records) != len(pixels):
        raise ValueError("取点数量不足")
    ids, reads, wire_ids, coords = set(), set(), set(), []
    for i, (p, pixel) in enumerate(zip(records, pixels)):
        if (not isinstance(p, dict) or p.get("slot") != i or p.get("pixel") != pixel
                or p.get("context") != context or not p.get("request_id") or p["request_id"] in ids
                or type(p.get("read_ns")) is not int or p["read_ns"] in reads
                or type(p.get("requested_ns")) is not int or not 0 < p["requested_ns"] < p["read_ns"]
                or not p.get("source") or not p.get("recorded_at") or not p.get("view_context_id")
                or not isinstance(p.get("xy_mm"), dict)):
            raise ValueError(f"第 {i+1} 点身份、像素或坐标系不符，请重新取点")
        if context["xy_backend"] == "g474":
            wire = p.get("wire_request_id")
            if (not isinstance(wire, str) or not wire.startswith(context["xy_session"]+".")
                    or wire in wire_ids):
                raise ValueError("坐标查询号重复或不属于本次连接")
            wire_ids.add(wire)
        ids.add(p["request_id"])
        reads.add(p["read_ns"])
        coords.append(tuple(xy_units(p["xy_mm"].get(k)) for k in ("x_mm", "y_mm")))
    if len(set(coords)) != len(coords):
        raise ValueError("发现重复位置，请分别对准各点重录")
    return coords


def corner_bounds(records, context):
    """四角顺序任意，拒绝共线或有内点的四边形。"""
    xy = check_points(records, context, sights(context["image_mode"]))
    cx, cy = (sum(axis)/4 for axis in zip(*xy))
    ring = sorted(xy, key=lambda p: math.atan2(p[1]-cy, p[0]-cx))
    for a, b, c in zip(ring, ring[1:]+ring[:1], ring[2:]+ring[:2]):
        if (b[0]-a[0])*(c[1]-a[1]) <= (b[1]-a[1])*(c[0]-a[0]):
            raise ValueError("四个角须形成凸四边形，不能有共线点或内点")
    xs, ys = zip(*xy)
    return {k: v / XY_UNITS_PER_MM for k, v in zip(("x_min_mm", "x_max_mm", "y_min_mm", "y_max_mm"),
                                                    (min(xs), max(xs), min(ys), max(ys)))}


def fit_field(records, rect, magnification):
    """前四点拟合同一特征移到准星时的 Δ平台 = M @ Δ像素。第五点只用于复核。"""
    if not isinstance(magnification, str) or not magnification.strip() or len(magnification) > 64:
        raise ValueError("请填写实际倍率或固定光路标识")
    if not isinstance(records, list) or len(records) not in (4, 5) or not all(isinstance(p, dict) for p in records):
        raise ValueError("请先完成四角取点")
    context = records[0]["context"]
    mode = image_mode(context["image_mode"])
    if context != point_context(context, {**mode, "camera_stream_id": context.get("camera_stream_id")}):
        raise ValueError("原始取点上下文不完整")
    if not rect:
        raise ValueError("请框选有效区")
    pixels = sights(mode, rect)
    coords = check_points(records, context, pixels[:len(records)])
    xy = np.asarray(coords, float) / XY_UNITS_PER_MM
    offsets = np.array(pixels[:4]) - pixels[4]
    origin = xy[:4].mean(axis=0)
    # 矩形中心化后两列正交，按列独立最小二乘，镜像不用特殊处理。
    matrix = ((xy[:4]-origin).T @ offsets) / (offsets**2).sum(axis=0)
    if np.linalg.cond(matrix) > 100 or min(np.linalg.norm(matrix, axis=0) * (np.array(rect[2:])-1)) < .001:
        raise ValueError("变换退化或位移过小，请扩大有效区并核对四角顺序")
    inverse = np.linalg.inv(matrix)
    residual = xy[:4] - origin - offsets @ matrix.T
    err_px = np.linalg.norm(residual @ inverse.T, axis=1)
    err_mm = np.linalg.norm(residual, axis=1)
    limit = .02 * (min(rect[2:])-1)  # 软件筛查线，非机械精度
    center = None
    if len(records) == 5:
        if records[4]["requested_ns"] <= max(p["read_ns"] for p in records[:4]):
            raise ValueError("四角变化后须重新独立记录中心")
        delta = xy[4] - origin
        center = {"error_mm": float(np.linalg.norm(delta)), "error_px": float(np.linalg.norm(inverse @ delta))}
    return {"schema": "asi_field_v1", "magnification": magnification.strip(), "image_mode": mode,
            "rect_px": list(rect), "records": copy.deepcopy(records), "center_xy_mm": origin.tolist(),
            "pixel_to_stage": matrix.tolist(), "stage_to_pixel": inverse.tolist(),
            "det_sign": 1 if np.linalg.det(matrix) > 0 else -1,
            "corner_error_mm": err_mm.tolist(), "corner_error_px": err_px.tolist(),
            "rms_mm": float(np.sqrt(np.mean(err_mm**2))), "limit_px": limit, "center_check": center,
            "passed": bool(max(err_px) <= limit and center and center["error_px"] <= limit)}


def check_field(profile, camera, magnification):
    """不信任文件中的通过标志和系数。只复用尺度，不复用保存时的平台原点。"""
    try:
        if (not isinstance(profile, dict) or profile.get("schema") != "asi_field_v1"
                or profile.get("image_mode") != image_mode(camera)
                or profile.get("magnification") != magnification.strip()):
            raise ValueError("标定版本、相机、模式或倍率不符")
        fit = fit_field(profile["records"], profile["rect_px"], magnification)
        if not fit["passed"]:
            raise ValueError("四角残差超限或中心复核未通过")
        for k, value in fit.items():
            if k == "center_check" and all(math.isclose(profile[k][unit], v, rel_tol=1e-9, abs_tol=1e-12)
                                           for unit, v in value.items()):
                continue
            if k in ("pixel_to_stage", "stage_to_pixel", "corner_error_mm", "corner_error_px", "rms_mm", "center_xy_mm"):
                arr = np.asarray(profile[k], float)
                if arr.shape == np.shape(value) and np.allclose(arr, value, rtol=1e-9, atol=1e-12):
                    continue
            if profile[k] != value:
                raise ValueError("标定数据与原始记录不一致")
        return fit
    except (KeyError, TypeError, IndexError, AttributeError, OverflowError, np.linalg.LinAlgError) as error:
        raise ValueError("标定配置损坏或字段缺失") from error


def save_field(path, profile):
    from ScanStorage import write_json
    write_json(path, check_field(profile, profile["image_mode"], profile["magnification"]))


def load_field(path, camera, magnification):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    return check_field(data, camera, magnification)


def overlap_fraction(profile, dx, dy):
    """平移在图像轴上的分量决定两个相同有效矩形的相交面积比例。"""
    inv = profile["stage_to_pixel"]
    spans = profile["rect_px"][2:]
    return math.prod(max(0, 1 - abs(u*dx + v*dy)/(span-1)) for (u, v), span in zip(inv, spans))


def field_geometry(profile, overlap):
    if type(overlap) not in (float, int) or not 0 <= overlap < 1:
        raise ValueError("目标重叠率须在 0% 至 100% 之间，不含 100%")
    pixels = np.array(sights(profile["image_mode"], profile["rect_px"])[:4])
    center = np.array(sights(profile["image_mode"])[0])
    spans = 2 * np.minimum(center-pixels[0], pixels[2]-center)
    if min(spans) <= 0:
        raise ValueError("有效区须包围图像中心，才能用中心准星规划覆盖")
    # 以中心准星为原点，构造内接的台轴矩形。角落也要满足 |M^-1| @ size <= spans。
    b = np.abs(np.array(profile["stage_to_pixel"])) / spans[:, None]
    size = 1 / b.max(axis=0)
    size /= (b @ size).max()
    step = []
    for axis, width in enumerate(size):
        units = math.floor(width * (1-overlap) * XY_UNITS_PER_MM + 1e-9)
        # 同时满足实际旋转画幅的面积重叠约束。
        lo, hi = 0, units
        while lo < hi:
            mid = (lo+hi+1)//2
            d = mid/XY_UNITS_PER_MM
            fraction = overlap_fraction(profile, d if axis == 0 else 0, d if axis == 1 else 0)
            if fraction + 1e-12 >= overlap:
                lo = mid
            else:
                hi = mid-1
        if not 1 <= lo <= MAX_XY_MOVE_MM*XY_UNITS_PER_MM:
            raise ValueError("按重叠率计算的步长超出 0.0001–10 mm，请调整重叠率")
        step.append(lo/XY_UNITS_PER_MM)
    return {"inner_mm": size.tolist(), "step_mm": step,
            "footprint_mm": ((center - pixels) @ np.array(profile["pixel_to_stage"]).T).tolist()}


if __name__ == "__main__":
    from main import main
    main(calibration=True)
