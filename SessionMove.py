"""只接收当前 WorkSession 的目录、创建时的身份和用户确认的目标根。"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import tempfile


def same_volume(source, root):
    return source.stat().st_dev == root.stat().st_dev


def identity(directory):
    info = directory.stat()
    return info.st_dev, info.st_ino


def check_root_location(root):
    for folder in (root, *root.parents):
        if any(os.path.lexists(folder / name) for name in ("session.json", "run.json")):
            raise ValueError("请选择会话外的保存根目录，不能写入已有会话、Run 或其子目录")


def check_cancel(cancel):
    if cancel.is_set():
        raise InterruptedError("已取消迁移，继续使用原目录")


def manifest(source, cancel):
    files = {}
    def visit(folder):
        for path in folder.iterdir():
            check_cancel(cancel)
            info = path.lstat()
            if (path.is_symlink() or getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT
                    or not (stat.S_ISREG(info.st_mode) or stat.S_ISDIR(info.st_mode))):
                raise ValueError(f"会话内有链接或特殊文件，不能迁移 {path.name}")
            directory = stat.S_ISDIR(info.st_mode)
            files[path.relative_to(source)] = (directory, info.st_size, info.st_mtime_ns, info.st_ino)
            if directory:
                visit(path)
    visit(source)
    return files


def copy_verified(source, target, cancel, advance):
    original = hashlib.sha256()
    with source.open("rb") as src, target.open("xb") as dst:
        while block := src.read(1024 * 1024):
            check_cancel(cancel)
            if dst.write(block) != len(block):
                raise OSError("复制时写入不完整")
            original.update(block)
            advance(len(block))
        dst.flush()
        os.fsync(dst.fileno())
    copied = hashlib.sha256()
    with target.open("rb") as dst:
        while block := dst.read(1024 * 1024):
            check_cancel(cancel)
            copied.update(block)
            advance(len(block))
    if original.digest() != copied.digest():
        raise OSError(f"副本校验失败 {source.name}")
    shutil.copystat(source, target)


def relocate(source, expected_id, root, cancel, progress):
    """由日志线程关闭句柄后调用。最后一次取消检查和发布之前，所有路径仍指向原件。"""
    check_cancel(cancel)
    root = Path(root).resolve(strict=True)
    target = root / source.name
    check_root_location(root)
    if not root.is_dir() or root.is_relative_to(source) or source.is_relative_to(target):
        raise ValueError("不能迁入当前会话、其他会话或其数据子目录")
    if os.path.lexists(target):
        raise FileExistsError(f"目标已有同名目录，不覆盖 {target}")
    if source.resolve(strict=True) != source or identity(source) != expected_id:
        raise ValueError("当前会话目录身份已改变")
    entries = manifest(source, cancel)
    info = json.loads((source / "session.json").read_text(encoding="utf-8"))
    if info.get("schema_version") != 1 or info.get("session_id") != source.name:
        raise ValueError("当前会话索引身份不匹配")

    def publish(folder):
        if identity(source) != expected_id or os.path.lexists(target):
            raise FileExistsError("源目录变化或目标重名，未覆盖")
        check_cancel(cancel)
        folder.rename(target)  # Windows 同卷改名，目标已存在时失败。

    if same_volume(source, root):
        publish(source)
        return target, False

    size = sum(n for directory, n, *_ in entries.values() if not directory)
    if shutil.disk_usage(root).free < size + 1048576:
        raise OSError("目标盘空间不足，无法复制完整会话")
    completed = previous = 0
    def advance(count):
        nonlocal completed, previous
        completed += count
        percent = min(99, completed * 100 // max(1, size * 2))
        if percent > previous:
            progress(percent)
            previous = percent

    # 临时目录只包含此次创建的副本。正式目标从未用作暂存区，失败不清理源目录。
    with tempfile.TemporaryDirectory(dir=root, prefix=".copy-session-") as temp:
        stage = Path(temp) / source.name
        stage.mkdir()
        for relative, (directory, *_) in entries.items():
            check_cancel(cancel)
            if directory:
                (stage / relative).mkdir()
            else:
                copy_verified(source / relative, stage / relative, cancel, advance)
        if manifest(source, cancel) != entries:
            raise OSError("复制期间源文件发生变化，未切换目录")
        publish(stage)
    return target, True
