"""在线会话的保存位置、日志反馈和空闲时切换目录。"""
import time
from pathlib import Path

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QWidget, QDialog, QHBoxLayout, QVBoxLayout, QPushButton, QLabel, QLineEdit, QMessageBox, QFileDialog

from WorkSession import WorkSession
from SessionMove import same_volume


class SessionBar(QWidget):
    def __init__(self, window):
        super().__init__()
        self.window = window
        self.retired = []
        self.deadline = None
        layout = QHBoxLayout(self)
        layout.setContentsMargins(12, 2, 12, 2)
        self.label = QLabel("本次保存")
        self.path = QLineEdit()
        self.path.setReadOnly(True)
        self.change = QPushButton("换目录…")
        self.change.clicked.connect(self.choose)
        layout.addWidget(self.label)
        layout.addWidget(self.path, 1)
        layout.addWidget(self.change)
        window.scan_output.setReadOnly(True)
        window.scan_output.hide()
        window.btn_scan_output.hide()
        self.bind(window.runtime)
        # DirectConnection 仅复制少量字段到队列，不访问控件，避免晚到事件写入新会话。
        window.control_thread.text_ready.connect(self.control_message, Qt.DirectConnection)
        window.control_thread.result_ready.connect(self.control_result, Qt.DirectConnection)
        window.camera_thread.text_ready.connect(self.camera_message, Qt.DirectConnection)
        window.scan_thread.task_result.connect(self.task_result, Qt.DirectConnection)

    def bind(self, session):
        w = self.window
        w.runtime = w.control_thread.runtime = w.scan_thread.runtime = session
        w.camera_thread.save_session = session.directory
        w.scan_thread.session_dir = session.directory
        self.show_path()
        session.failed.connect(self.show_error)
        session.moved.connect(self.finish_move)
        session.progress.connect(self.show_progress)
        session.control_event(w.control_thread, "devices", mode=w.camera_thread.mode,
            xy_port=w.control_thread.xy_port, z_port=w.control_thread.z_port,
            xy_backend=w.control_thread.xy_backend, z_backend=w.control_thread.z_backend)

    def show_path(self):
        w = self.window
        session = w.runtime
        w.scan_output.setText(str(session.directory))
        self.path.setText(str(session.directory))
        self.path.setToolTip(str(session.log_path))
        self.label.setText("本次保存")
        self.label.setStyleSheet("")
        self.label.setToolTip("运行日志 " + str(session.log_path))
        if session.error:
            self.show_error(session.error)

    def show_error(self, message):
        self.label.setText("日志写入失败")
        self.label.setStyleSheet("color:#aa2934;font-weight:bold")
        self.label.setToolTip(message)

    def camera_message(self, message):
        if not message.startswith("采图："):
            w = self.window
            w.runtime.log("camera", task_id=w.camera_thread.camera_owner, message=message)

    def control_message(self, message):
        w = self.window
        fault = any(k in message for k in ("超时", "失效", "错误", "失败", "未就绪", "未确认", "异常"))
        w.runtime.control_event(w.control_thread, "control", task_id=w.control_thread.control_owner,
                                message=message, fault=fault)

    def control_result(self, result):
        if result["command"] == "snapshot" and result["status"] == "completed":
            return
        w = self.window
        fields = {k: result.get(k) for k in ("command", "axis", "request_id", "wire_request_id",
                  "stop_request_id", "wire_status", "wire_error_code", "stop_error_code", "status", "error",
                  "stop_confirmed", "motion_outcome_unknown", "target_steps", "target_xy_mm", "xy_readback_mm",
                  "emitted_steps", "count_exact") if result.get(k) is not None}
        w.runtime.control_event(w.control_thread, "control_result", task_id=result.get("owner"),
                                fault=result["status"] != "completed", **fields)

    def task_result(self, result):
        w = self.window
        w.runtime.control_event(w.control_thread, "task_finished", task_id=result.get("run_id"),
            task=w.scan_thread.task_kind, status=result["status"], committed_count=result.get("committed_count"),
            error=result.get("error"), cleanup_error=result.get("cleanup_error"), fault=result["status"] == "failed")

    def check_idle(self):
        w = self.window
        if w.runtime.moving:
            raise ValueError("当前会话正在迁移")
        camera, control = w.camera_thread, w.control_thread
        if (w.scan_active or w.scan_thread.isRunning() or w.pending_point or w.closing or control.busy
                or control.control_owner != "manual" or w.jog_button):
            raise ValueError("请等待运动、取点和扫描结束")
        with camera.exposure_lock:
            if (camera.camera_owner != "manual" or camera.camera_busy or camera.manual_processing
                    or camera.recording or camera.auto_capture or camera.one_frame_ready or not camera.commands.empty()):
                raise ValueError("请先结束录像、截图或相机任务")
        files = w.scan_panel.file_thread
        with files.condition:
            if files.jobs or files.replies or files.current:
                raise ValueError("请等待图像读取或导出完成")

    def choose(self):
        session = self.window.runtime
        if session.moving:
            self.cancel_move()
            return
        try:
            self.check_idle()
            root = QFileDialog.getExistingDirectory(self, "选择新的保存根目录", str(session.root))
            if not root:
                return
            root = Path(root).resolve(strict=True)
            method = ("同盘改名，原位置不再保留本次会话" if same_volume(session.directory, root)
                      else "跨盘复制并校验，原件保留在原盘")
            dialog = QDialog(self.window)
            dialog.setWindowTitle("更换保存位置")
            dialog.setMinimumWidth(540)
            layout = QVBoxLayout(dialog)
            note = QLabel(f"当前会话\n{session.directory}\n\n迁移本次到\n{root / session.directory.name}\n{method}"
                          f"\n\n新建会话仅将后续采集保存到\n{root}\n已有文件留在原处。")
            note.setTextFormat(Qt.PlainText)
            note.setWordWrap(True)
            note.setTextInteractionFlags(Qt.TextSelectableByMouse)
            layout.addWidget(note)
            buttons = QHBoxLayout()
            for code, title in enumerate(("迁移本次", "新建会话", "取消"), 1):
                button = QPushButton(title)
                button.setAutoDefault(False)
                button.clicked.connect(lambda checked, result=code: dialog.done(result))
                buttons.addWidget(button)
            button.setDefault(True)
            button.setFocus()
            layout.addLayout(buttons)
            choice = dialog.exec_()
            dialog.deleteLater()
            if choice == 1:
                self.start_move(root)
            elif choice == 2:
                self.start_new(root)
        except (OSError, ValueError, RuntimeError) as error:
            session.log("change_rejected", reason=str(error))
            QMessageBox.warning(self, "保存位置未变", str(error))

    def start_new(self, root):
        self.check_idle()
        old = self.window.runtime
        if Path(root).resolve().is_relative_to(old.directory):
            raise ValueError("不能在当前会话内部新建会话")
        session = WorkSession(root)
        old.log("new_session", next_session=str(session.directory))
        self.bind(session)
        old.close("切换保存目录")
        self.retired.append(old)
        self.window.remember_root(session.root)

    def start_move(self, root):
        w = self.window
        files = w.scan_panel.file_thread
        # 复核弹窗打开期间发生的变化。持锁只做状态切换和入队。
        with w.control_thread.command_lock, w.camera_thread.exposure_lock, files.condition:
            self.check_idle()
            w.runtime.request_move(root)
            files.moving_session = w.camera_thread.moving_session = True
        self.change.setText("取消迁移")
        self.label.setText("正在迁移")
        w.btn_history.setEnabled(False)
        for widget in (w.control_scroll, w.launch, w.scan_panel):
            widget.setEnabled(False)

    def show_progress(self, percent):
        if self.window.runtime.moving and not self.window.runtime.cancel_move.is_set():
            self.label.setText(f"复制校验 {percent}%")

    def cancel_move(self):
        self.window.runtime.cancel_move.set()
        self.label.setText("正在取消迁移")

    def finish_move(self, result):
        w = self.window
        session = w.runtime
        if not session.moving:
            return
        session.moving = False
        w.scan_panel.file_thread.moving_session = w.camera_thread.moving_session = False
        self.change.setText("换目录…")
        for widget in (w.control_scroll, w.launch, w.scan_panel):
            widget.setEnabled(True)
        if "error" in result:
            w.status_label.setText("迁移未完成，保存位置未变 " + result["error"])
        else:
            old, new = result["old"], result["directory"]
            w.camera_thread.save_session = w.scan_thread.session_dir = new
            if w.scan_thread.run_dir and w.scan_thread.run_dir.parent == old:
                w.scan_thread.run_dir = new / w.scan_thread.run_dir.name
            w.scan_thread.session_context = None
            if w.scan_thread.config and w.scan_thread.config.get("output_dir") == str(old):
                w.scan_thread.config["output_dir"] = str(new)
            w.scan_panel.relocate_session(old, new)
            w.scan_status.setToolTip(w.scan_status.toolTip().replace(str(old), str(new)))
            w.status_label.setText("迁移完成，原件保留在原盘" if result["copied"] else "本次会话已移至新目录")
            w.remember_root(session.root)
        self.show_path()
        w.update_xy_controls()

    def finish(self):
        # 设备和扫描线程已退出。正常关窗等队列排空，文件系统异常时不无限等待。
        if self.window.runtime.moving:
            return False
        if self.deadline is None:
            self.deadline = time.monotonic() + 1.5
            self.window.runtime.close()
        return time.monotonic() >= self.deadline or all(
            s.finished.is_set() for s in [self.window.runtime, *self.retired])
