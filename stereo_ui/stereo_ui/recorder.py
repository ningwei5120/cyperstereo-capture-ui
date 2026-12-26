"""数据集录制:封装 ros2 bag record 子进程,结束后解析 metadata.yaml 生成摘要。"""

import os
import re
import signal
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

import yaml

from PyQt5.QtCore import QObject, pyqtSignal


def sanitize_folder_name(name):
    """去掉文件夹名中的非法字符;空名返回 None。"""
    name = re.sub(r'[\\/:*?"<>|\s]+', '_', name.strip())
    name = name.strip('._')
    return name or None


def human_size(num_bytes):
    size = float(num_bytes)
    for unit in ('B', 'KB', 'MB', 'GB', 'TB'):
        if size < 1024 or unit == 'TB':
            if unit == 'B':
                return f'{int(size)} {unit}'
            return f'{size:.2f} {unit}'
        size /= 1024
    return f'{size:.2f} TB'


def default_dataset_name():
    return 'dataset_' + datetime.now().strftime('%Y%m%d_%H%M%S')


def dir_size(path):
    total = 0
    for root, _dirs, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total


def build_summary(bag_path):
    """读取 rosbag2 的 metadata.yaml 并统计磁盘信息,返回摘要字典。"""
    bag_path = Path(bag_path)
    meta_file = bag_path / 'metadata.yaml'
    summary = {
        'name': bag_path.name,
        'path': str(bag_path),
        'exists': bag_path.is_dir(),
        'size_bytes': dir_size(bag_path) if bag_path.is_dir() else 0,
        'duration_sec': 0.0,
        'message_count': 0,
        'start_time': None,
        'end_time': None,
        'topics': [],
        'files': [],
        'error': None,
    }
    if not meta_file.is_file():
        summary['error'] = 'metadata.yaml 不存在(录制可能未正常结束)'
        return summary
    try:
        meta = yaml.safe_load(meta_file.read_text())
        info = meta.get('rosbag2_bagfile_information', {})
        duration_ns = info.get('duration', {}).get('nanoseconds', 0)
        summary['duration_sec'] = duration_ns / 1e9
        summary['message_count'] = info.get('message_count', 0)
        start_ns = info.get('starting_time', {}).get('nanoseconds_since_epoch')
        if start_ns:
            t0 = datetime.fromtimestamp(start_ns / 1e9)
            summary['start_time'] = t0.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            summary['end_time'] = (
                datetime.fromtimestamp(start_ns / 1e9 + summary['duration_sec'])
                .strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            )
        for t in info.get('topics_with_message_count', []):
            tm = t.get('topic_metadata', {})
            summary['topics'].append({
                'name': tm.get('name', '?'),
                'type': tm.get('type', '?'),
                'count': t.get('message_count', 0),
            })
        summary['files'] = [f.get('path', '') for f in info.get('files', [])]
    except Exception as exc:  # noqa: BLE001
        summary['error'] = f'metadata.yaml 解析失败: {exc}'
    summary['size_human'] = human_size(summary['size_bytes'])
    return summary


class Recorder(QObject):
    """录制控制器。start() 返回 (ok, msg)。"""

    sig_log = pyqtSignal(str)
    sig_finished = pyqtSignal(dict)   # 摘要
    sig_started = pyqtSignal(str)     # bag 完整路径

    def __init__(self, parent=None):
        super().__init__(parent)
        self._proc = None
        self._waiter = None
        self._bag_path = None
        self._start_monotonic = None
        self._ros_setup = None

    def is_recording(self):
        return self._proc is not None and self._proc.poll() is None

    def elapsed(self):
        if self._start_monotonic is None:
            return 0.0
        return time.monotonic() - self._start_monotonic

    def set_ros_setup(self, setup_script):
        """录制子进程启动前要 source 的脚本路径(如 SDK install/setup.bash)。"""
        self._ros_setup = setup_script

    def _unique_path(self, base_dir, name):
        candidate = Path(base_dir) / name
        idx = 1
        while candidate.exists():
            candidate = Path(base_dir) / f'{name}_{idx}'
            idx += 1
        return candidate

    def start(self, base_dir, folder_name, topics):
        if self.is_recording():
            return False, '正在录制中,请先停止'
        name = sanitize_folder_name(folder_name)
        if name is None:
            return False, '文件夹名无效'
        if not topics:
            return False, '没有可录制的话题'
        base = Path(base_dir).expanduser()
        if not base.is_dir():
            try:
                base.mkdir(parents=True, exist_ok=True)
            except OSError as exc:
                return False, f'保存目录不可写: {exc}'
        bag_path = self._unique_path(base, name)

        sources = 'source /opt/ros/humble/setup.bash'
        if self._ros_setup:
            sources += f' && source {self._ros_setup}'
        topic_args = ' '.join(topics)
        cmd = (f'{sources} && exec ros2 bag record -o "{bag_path}" '
               f'{topic_args}')

        self.sig_log.emit(f'开始录制 -> {bag_path}')
        self.sig_log.emit(f'话题: {topic_args}')
        try:
            self._proc = subprocess.Popen(
                ['bash', '-lc', cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                preexec_fn=os.setsid,
            )
        except OSError as exc:
            self._proc = None
            return False, f'无法启动 ros2 bag record: {exc}'
        self._bag_path = str(bag_path)
        self._start_monotonic = time.monotonic()
        self._waiter = threading.Thread(target=self._wait, daemon=True)
        self._waiter.start()
        self.sig_started.emit(self._bag_path)
        return True, f'录制中: {bag_path}'

    def _wait(self):
        proc = self._proc
        out_lines = []
        if proc.stdout is not None:
            for line in proc.stdout:
                out_lines.append(line.rstrip())
        code = proc.wait()
        self.sig_log.emit(f'录制进程退出 (code={code})')
        if code != 0 and out_lines:
            for l in out_lines[-8:]:
                self.sig_log.emit(f'[rosbag] {l}')
        summary = build_summary(self._bag_path)
        summary['exit_code'] = code
        self._proc = None
        self._start_monotonic = None
        self.sig_finished.emit(summary)

    def stop(self):
        if not self.is_recording():
            return False, '当前没有录制任务'
        self.sig_log.emit('正在停止录制并写入 bag…')
        try:
            os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
        except (ProcessLookupError, PermissionError) as exc:
            return False, f'停止失败: {exc}'
        return True, '停止指令已发送,正在收尾…'
