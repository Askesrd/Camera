"""一次在线工作会话。日志只排队，写盘不占用控制、相机或界面线程。"""
import json
import queue
import tempfile
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import QObject, pyqtSignal

from ScanStorage import create_session
from SessionMove import check_root_location, identity, relocate


def check_save_root(value):
    if not str(value).strip():
        raise ValueError("请选择保存根目录")
    path = Path(value).expanduser().resolve()
    check_root_location(path)
    path.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path, prefix=".write-test-") as probe:
        probe.write(b"ok")
        probe.flush()
    return path


class WorkSession(QObject):
    failed = pyqtSignal(str)
    moved = pyqtSignal(object)
    progress = pyqtSignal(int)

    def __init__(self, root):
        super().__init__()
        self.root = check_save_root(root)
        self.directory = create_session(self.root)
        self.directory_id = identity(self.directory)
        self.moving = False
        self.cancel_move = threading.Event()
        self.log_path = self.directory / "runtime.jsonl"
        self.pending = queue.Queue(maxsize=4096)
        self.recent = deque(maxlen=20)
        self.error = None
        self.closing = False
        self.finished = threading.Event()
        self.writer = threading.Thread(target=self.write_log, name="runtime-log", daemon=True)
        self.writer.start()
        self.log("session_open", directory=str(self.directory))

    def wire(self, direction, line):
        # 只在发生异常时把最近的通信摘要附在对应事件上。
        self.recent.append((round(time.monotonic(), 3), direction, line[:130]))

    def log(self, event, *, fault=False, **fields):
        if self.closing or self.error:
            return
        item = dict(time=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    session_id=self.directory.name, event=event, **fields)
        if fault:
            item["recent_communication"] = list(self.recent.copy())
        try:
            self.pending.put_nowait(item)
        except queue.Full:
            self.report_failure("日志队列已满，后续日志未保存")

    def report_failure(self, text):
        if self.error is None:
            self.error = text
            self.failed.emit(text)

    def request_move(self, root):
        if self.closing or self.error or self.moving or self.finished.is_set():
            raise ValueError("会话正在关闭、日志异常或迁移中")
        self.cancel_move.clear()
        self.moving = True
        self.log("migration_requested", destination=str(root))
        try:
            self.pending.put_nowait(Path(root))
        except queue.Full:
            self.moving = False
            raise ValueError("日志队列已满，无法迁移")

    def move_files(self, root):
        old = self.directory
        try:
            target, copied = relocate(old, self.directory_id, root, self.cancel_move, self.progress.emit)
        except Exception as error:
            self.log("migration_failed", reason=str(error))
            return dict(old=old, error=str(error))
        self.directory, self.root = target, target.parent
        self.log_path = target / "runtime.jsonl"
        self.directory_id = identity(target)
        self.log("migration_completed", source=str(old), destination=str(target), source_kept=copied)
        return dict(old=old, directory=target, copied=copied)

    def write_log(self):
        # 文件队列中的目录请求是一处分界，前面的事件写完后关闭文件，后续事件暂存在队列。
        stream = None
        result = None
        try:
            stream = self.log_path.open("x", encoding="utf-8")
            while True:
                try:
                    item = self.pending.get(timeout=.1)
                except queue.Empty:
                    if self.closing:
                        break
                    continue
                if item is None:
                    break
                if isinstance(item, Path):
                    stream.close()
                    result = self.move_files(item)
                    stream = self.log_path.open("a", encoding="utf-8")
                    self.moved.emit(result)
                    result = None
                    continue
                stream.write(json.dumps(item, ensure_ascii=False, allow_nan=False) + "\n")
                stream.flush()
        except Exception as error:
            self.report_failure(str(error))
            if self.moving:
                self.moved.emit(result or dict(old=self.directory, error=str(error)))
        finally:
            if stream:
                try:
                    stream.close()
                except OSError as error:
                    self.report_failure(str(error))
            self.finished.set()

    def close(self, reason="关闭程序"):
        if not self.closing:
            self.cancel_move.set()
            self.log("session_close", reason=reason)
            self.closing = True
            try:
                self.pending.put_nowait(None)
            except queue.Full:
                pass  # 写线程排空后也会检查 closing。

    def control_event(self, control, event, **fields):
        # 只取内存快照。保活周期只在关键事件处记下，绝不为日志查询串口。
        snapshot = control.position_snapshot()
        state = {k: snapshot.get(k) for k in (
            "control_owner", "motion_busy", "connection_id", "view_context_id",
            "xy_ready", "xy_connection_id", "xy_session", "xy_coordinate_id", "xy_motion_locked",
            "xy_position_mm", "xy_profile", "z_backend", "z_motion_ready", "z_position_valid",
            "z_reference_id", "z_reference_confirmed", "z_command_steps", "z_controller_state", "allowed_z_range")}
        state.update(z_lease_ms=control.z_capabilities.get("LEASE_MS"),
                     z_keep_gap_ms=round(1000 * (time.monotonic() - control.z_keep_sent), 2)
                     if control.z_keep_id else None, last_keep_interval_ms=control.last_keep_interval_ms,
                     stop_requested=control.cancel_motion.is_set())
        self.log(event, state=state, **fields)
