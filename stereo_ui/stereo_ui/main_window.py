"""Cyperstereo 双目+IMU 采集上位机主窗口。

四大功能区:
1. 环境控制   —— 清除残留 ROS 节点 / 初始化环境
2. 相机与驱动 —— 打开相机,显示相机连接 / 驱动运行 / 数据发布状态
3. 数据显示   —— 左右目图像 + IMU 数值与曲线
4. 数据集录制 —— 选择保存地址与文件夹名,开始/停止录制,生成数据集摘要
"""

import os
import shutil
import subprocess
import time
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import Qt, QTimer, QUrl
from PyQt5.QtGui import QPixmap, QDesktopServices, QFont
from PyQt5.QtWidgets import (
    QFileDialog, QFormLayout, QGridLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QMessageBox,
    QPlainTextEdit, QPushButton, QSplitter, QTableWidget, QTableWidgetItem,
    QVBoxLayout, QWidget,
)

from .imu_plot import ImuPlotWidget, norm3
from .recorder import Recorder, default_dataset_name
from .ros_manager import (
    IMAGE_TOPICS, TOPIC_IMU, RosManager, StatusPoller, find_sdk_install,
)

GREEN = '#2ecc71'
RED = '#e74c3c'
GRAY = '#95a5a6'
ORANGE = '#f39c12'


def fmt_duration(seconds):
    seconds = max(0, int(seconds))
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return f'{h:02d}:{m:02d}:{s:02d}'


class VideoLabel(QLabel):
    """带占位文字的图像显示区,自动保持宽高比缩放。"""

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self._title = title
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(320, 240)
        self.setStyleSheet(
            'background:#101010;color:#555;border:1px solid #333;')
        self.setText(f'{title}\n等待数据…')
        self._pixmap = None

    def set_frame(self, qimg):
        self._pixmap = QPixmap.fromImage(qimg)
        self._update_pixmap()

    def clear_frame(self):
        self._pixmap = None
        self.setText(f'{self._title}\n等待数据…')

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._update_pixmap()

    def _update_pixmap(self):
        if self._pixmap is None or self._pixmap.isNull():
            return
        self.setPixmap(self._pixmap.scaled(
            self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))


class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle('Cyperstereo 双目+IMU 采集上位机')
        self.resize(1280, 860)

        self.ros = RosManager(self)
        self.recorder = Recorder(self)
        self.poller = StatusPoller(self.ros, self)
        sdk = find_sdk_install()
        if sdk:
            self.recorder.set_ros_setup(str(Path(sdk) / 'setup.bash'))

        self._build_ui()
        self._connect_signals()

        self.ros.start_ros()
        self.poller.start()
        self._rec_elapsed_timer = QTimer(self)
        self._rec_elapsed_timer.setInterval(500)
        self._rec_elapsed_timer.timeout.connect(self._update_rec_elapsed)
        self._last_frame_render = {0: 0.0, 1: 0.0}
        self.log('界面初始化完成')
        if sdk:
            self.log(f'已定位驱动工作空间: {sdk}')
        else:
            self.log('警告: 未找到 CyperstereoSDK/ros2/install,'
                     '请设置环境变量 CYPERSTEREO_SDK_INSTALL', color=ORANGE)

    # ------------------------------------------------------------------- UI
    def _build_ui(self):
        central = QWidget(self)
        root = QVBoxLayout(central)

        root.addWidget(self._build_env_group())
        root.addWidget(self._build_camera_group())

        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_image_group())
        splitter.addWidget(self._build_imu_group())
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        root.addWidget(splitter, stretch=1)

        root.addWidget(self._build_record_group())
        root.addWidget(self._build_log_group())
        self.setCentralWidget(central)
        self.statusBar().showMessage('就绪')

    def _dot(self, text):
        lbl = QLabel(text)
        lbl.setStyleSheet(f'color:{GRAY};font-size:14px;')
        return lbl

    def _build_env_group(self):
        box = QGroupBox('① 环境控制')
        lay = QHBoxLayout(box)
        self.btn_reset_env = QPushButton('初始化 / 清除 ROS 节点')
        self.btn_reset_env.setStyleSheet(
            'QPushButton{background:#c0392b;color:white;padding:6px 16px;'
            'font-weight:bold;border-radius:4px}'
            'QPushButton:hover{background:#e74c3c}')
        lay.addWidget(self.btn_reset_env)
        distro = os.environ.get('ROS_DISTRO', '未设置')
        self.lbl_ros_distro = QLabel(f'ROS 发行版: {distro}')
        self.lbl_daemon = QLabel('ROS Daemon: 未知')
        lay.addWidget(self.lbl_ros_distro)
        lay.addWidget(self.lbl_daemon)
        lay.addStretch(1)
        hint = QLabel('将终止 capture_image_imu / ros2 bag 等残留进程并重启 daemon')
        hint.setStyleSheet('color:#888;')
        lay.addWidget(hint)
        return box

    def _build_camera_group(self):
        box = QGroupBox('② 相机与驱动')
        lay = QHBoxLayout(box)
        self.btn_open_cam = QPushButton('打开相机')
        self.btn_open_cam.setStyleSheet(
            'QPushButton{background:#27ae60;color:white;padding:6px 20px;'
            'font-weight:bold;border-radius:4px}'
            'QPushButton:hover{background:#2ecc71}')
        self.btn_close_cam = QPushButton('关闭相机')
        self.btn_close_cam.setStyleSheet(
            'QPushButton{background:#7f8c8d;color:white;padding:6px 20px;'
            'border-radius:4px}'
            'QPushButton:hover{background:#95a5a6}')
        lay.addWidget(self.btn_open_cam)
        lay.addWidget(self.btn_close_cam)
        lay.addSpacing(20)
        self.lbl_usb = self._dot('● 相机连接: 检测中…')
        self.lbl_driver = self._dot('● 驱动进程: 未知')
        self.lbl_pub = self._dot('● 数据发布: 未知')
        lay.addWidget(self.lbl_usb)
        lay.addWidget(self.lbl_driver)
        lay.addWidget(self.lbl_pub)
        lay.addStretch(1)
        self.lbl_time = QLabel(datetime.now().strftime('%Y-%m-%d %H:%M:%S'))
        lay.addWidget(self.lbl_time)
        return box

    def _build_image_group(self):
        box = QGroupBox('③ 相机画面')
        lay = QVBoxLayout(box)
        grid = QGridLayout()
        self.video0 = VideoLabel('左目 /cam0')
        self.video1 = VideoLabel('右目 /cam1')
        grid.addWidget(self.video0, 0, 0)
        grid.addWidget(self.video1, 0, 1)
        lay.addLayout(grid)
        self.lbl_fps0 = QLabel('左目 FPS: 0.0')
        self.lbl_fps1 = QLabel('右目 FPS: 0.0')
        row = QHBoxLayout()
        row.addWidget(self.lbl_fps0)
        row.addWidget(self.lbl_fps1)
        row.addStretch(1)
        lay.addLayout(row)
        return box

    def _build_imu_group(self):
        box = QGroupBox('③ IMU 数据 /imu0')
        lay = QVBoxLayout(box)
        form = QFormLayout()
        mono = QFont('Monospace')
        mono.setStyleHint(QFont.TypeWriter)
        self.vals = {}
        for key, label in (
                ('ax', '加速度 X (m/s²)'), ('ay', '加速度 Y'), ('az', '加速度 Z'),
                ('gx', '角速度 X (rad/s)'), ('gy', '角速度 Y'), ('gz', '角速度 Z'),
                ('stamp', '时间戳 (s)'), ('hz', 'IMU 频率')):
            v = QLabel('—')
            v.setFont(mono)
            v.setStyleSheet('color:#2c3e50;')
            self.vals[key] = v
            form.addRow(label + ':', v)
        lay.addLayout(form)
        self.imu_plot = ImuPlotWidget()
        lay.addWidget(QLabel('模长历史(蓝=|acc|, 红=|gyro|):'))
        lay.addWidget(self.imu_plot)
        legend = QLabel('蓝: |加速度|   红: |角速度|')
        legend.setStyleSheet('color:#888;')
        lay.addWidget(legend)
        return box

    def _build_record_group(self):
        box = QGroupBox('④ 数据集录制(rosbag2)')
        lay = QVBoxLayout(box)
        row1 = QHBoxLayout()
        row1.addWidget(QLabel('保存地址:'))
        self.edt_dir = QLineEdit(str(Path.home() / 'datasets'))
        self.btn_browse = QPushButton('浏览…')
        row1.addWidget(self.edt_dir, stretch=1)
        row1.addWidget(self.btn_browse)
        lay.addLayout(row1)

        row2 = QHBoxLayout()
        row2.addWidget(QLabel('文件夹名称:'))
        self.edt_name = QLineEdit(default_dataset_name())
        self.btn_gen_name = QPushButton('生成默认名')
        self.btn_start_rec = QPushButton('● 开始录制')
        self.btn_start_rec.setStyleSheet(
            'QPushButton{background:#c0392b;color:white;padding:6px 18px;'
            'font-weight:bold;border-radius:4px}'
            'QPushButton:hover{background:#e74c3c}')
        self.btn_stop_rec = QPushButton('■ 停止并保存')
        self.btn_stop_rec.setEnabled(False)
        self.btn_stop_rec.setStyleSheet(
            'QPushButton{background:#2980b9;color:white;padding:6px 18px;'
            'font-weight:bold;border-radius:4px}')
        self.lbl_rec_status = QLabel('未在录制')
        self.lbl_rec_status.setStyleSheet(f'color:{GRAY};')
        self.lbl_rec_time = QLabel('00:00:00')
        self.lbl_rec_time.setStyleSheet('font-size:18px;font-weight:bold;')
        row2.addWidget(self.edt_name, stretch=1)
        row2.addWidget(self.btn_gen_name)
        row2.addWidget(self.btn_start_rec)
        row2.addWidget(self.btn_stop_rec)
        row2.addWidget(self.lbl_rec_status)
        row2.addWidget(self.lbl_rec_time)
        lay.addLayout(row2)

        self.summary_table = QTableWidget(0, 2)
        self.summary_table.setHorizontalHeaderLabels(['项目', '值'])
        self.summary_table.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents)
        self.summary_table.horizontalHeader().setSectionResizeMode(
            1, QHeaderView.Stretch)
        self.summary_table.setMaximumHeight(190)
        lay.addWidget(self.summary_table)
        row3 = QHBoxLayout()
        self.btn_open_dir = QPushButton('打开数据集所在文件夹')
        self.btn_open_dir.setEnabled(False)
        self._last_bag_path = None
        row3.addWidget(self.btn_open_dir)
        row3.addStretch(1)
        lay.addLayout(row3)
        return box

    def _build_log_group(self):
        box = QGroupBox('运行日志')
        lay = QVBoxLayout(box)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(2000)
        self.log_view.setStyleSheet(
            'background:#0d1117;color:#c9d1d9;'
            'font-family:Monospace;font-size:11px;')
        lay.addWidget(self.log_view)
        return box

    # ------------------------------------------------------------- 信号连接
    def _connect_signals(self):
        self.btn_reset_env.clicked.connect(self.on_reset_env)
        self.btn_open_cam.clicked.connect(self.on_open_camera)
        self.btn_close_cam.clicked.connect(self.on_close_camera)
        self.btn_browse.clicked.connect(self.on_browse_dir)
        self.btn_gen_name.clicked.connect(
            lambda: self.edt_name.setText(default_dataset_name()))
        self.btn_start_rec.clicked.connect(self.on_start_recording)
        self.btn_stop_rec.clicked.connect(self.on_stop_recording)
        self.btn_open_dir.clicked.connect(self.on_open_bag_dir)

        self.ros.sig_image.connect(self.on_image)
        self.ros.sig_imu.connect(self.on_imu)
        self.ros.sig_log.connect(self.log)
        self.ros.sig_driver_proc.connect(
            lambda running, msg: self.log(msg))
        self.poller.sig_status.connect(self.on_status)

        self.recorder.sig_log.connect(self.log)
        self.recorder.sig_started.connect(self.on_rec_started)
        self.recorder.sig_finished.connect(self.on_rec_finished)

    # --------------------------------------------------------------- 环境控制
    def on_reset_env(self):
        self.log('—— 开始清理 ROS 环境 ——')
        if self.recorder.is_recording():
            self.recorder.stop()
        if self.ros.driver_running():
            self.ros.stop_driver()

        killed = []
        for pattern in ('capture_image_imu', 'ros2 bag record',
                        'mock_publisher'):
            rc = subprocess.run(
                ['pkill', '-f', pattern],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL).returncode
            if rc == 0:
                killed.append(pattern)
        if killed:
            self.log(f'已终止残留进程: {", ".join(killed)}')
        else:
            self.log('没有发现残留的 ROS 节点进程')

        ros2 = shutil.which('ros2')
        if ros2:
            subprocess.run(['ros2', 'daemon', 'stop'],
                           stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, timeout=10)
            self.log('ROS daemon 已重启')
        else:
            self.log('未找到 ros2 命令', color=ORANGE)
        self.video0.clear_frame()
        self.video1.clear_frame()
        self.log('—— 环境初始化完成 ——')

    # --------------------------------------------------------------- 相机驱动
    def on_open_camera(self):
        if not self.ros.driver_running():
            self.ros.start_driver()
        else:
            self.log('驱动进程已在运行')

    def on_close_camera(self):
        self.ros.stop_driver()

    def on_status(self, st):
        self._set_dot(self.lbl_usb, st['usb'], '相机连接')
        self._set_dot(self.lbl_driver, st['driver_proc'], '驱动进程')
        active = set(st.get('active', []))
        n_img = sum(1 for t in IMAGE_TOPICS if t in active)
        imu_on = TOPIC_IMU in active
        if n_img > 0 or imu_on:
            txt = f'数据发布: {n_img} 路图像'
            txt += ' + IMU' if imu_on else ''
            self._set_dot(self.lbl_pub, True, txt)
        else:
            self._set_dot(self.lbl_pub, False, '数据发布: 无数据流')
        self.lbl_time.setText(datetime.now().strftime('%Y-%m-%d %H:%M:%S'))
        if not st['sdk_install']:
            self.statusBar().showMessage(
                '警告: 未找到驱动工作空间(CYPERSTEREO_SDK_INSTALL)', 3000)

    def _set_dot(self, lbl, ok, text):
        color = GREEN if ok else RED
        lbl.setStyleSheet(f'color:{color};font-size:14px;')
        lbl.setText(f'● {text}: {"正常" if ok else "未就绪"}')

    # --------------------------------------------------------------- 数据显示
    def on_image(self, cam, qimg, fps):
        # 显示节流:每路相机最多 ~15Hz 刷新,降低 CPU 占用
        now = time.monotonic()
        last = self._last_frame_render.get(cam, 0.0)
        if now - last < 0.066:
            if cam == 0:
                self.lbl_fps0.setText(f'左目 FPS: {fps:.1f}')
            else:
                self.lbl_fps1.setText(f'右目 FPS: {fps:.1f}')
            return
        self._last_frame_render[cam] = now
        if cam == 0:
            self.video0.set_frame(qimg)
            self.lbl_fps0.setText(f'左目 FPS: {fps:.1f}')
        elif cam == 1:
            self.video1.set_frame(qimg)
            self.lbl_fps1.setText(f'右目 FPS: {fps:.1f}')

    def on_imu(self, ax, ay, az, gx, gy, gz, stamp, hz):
        self.vals['ax'].setText(f'{ax:+.4f}')
        self.vals['ay'].setText(f'{ay:+.4f}')
        self.vals['az'].setText(f'{az:+.4f}')
        self.vals['gx'].setText(f'{gx:+.4f}')
        self.vals['gy'].setText(f'{gy:+.4f}')
        self.vals['gz'].setText(f'{gz:+.4f}')
        self.vals['stamp'].setText(f'{stamp:.6f}')
        self.vals['hz'].setText(f'{hz:.1f} Hz')
        self.imu_plot.add_sample(norm3(ax, ay, az), norm3(gx, gy, gz))

    # --------------------------------------------------------------- 录制
    def on_browse_dir(self):
        d = QFileDialog.getExistingDirectory(
            self, '选择数据集保存目录', self.edt_dir.text())
        if d:
            self.edt_dir.setText(d)

    def _record_topics(self):
        """录制当前真实有数据流的话题(图像 + IMU)。"""
        active = set(self.ros.active_topics(stale=5.0))
        topics = [t for t in IMAGE_TOPICS if t in active]
        if TOPIC_IMU in active:
            topics.append(TOPIC_IMU)
        return topics

    def on_start_recording(self):
        topics = self._record_topics()
        if not topics:
            QMessageBox.warning(
                self, '无法录制', '当前没有可录制的话题。\n'
                '请先打开相机并确认数据发布状态为绿色。')
            self.log('录制被拒绝: 无可用话题', color=ORANGE)
            return
        ok, msg = self.recorder.start(
            self.edt_dir.text(), self.edt_name.text(), topics)
        if not ok:
            QMessageBox.warning(self, '无法录制', msg)
            self.log(msg, color=ORANGE)

    def on_rec_started(self, bag_path):
        self._last_bag_path = bag_path
        self.btn_start_rec.setEnabled(False)
        self.btn_stop_rec.setEnabled(True)
        self.btn_browse.setEnabled(False)
        self.edt_dir.setEnabled(False)
        self.edt_name.setEnabled(False)
        self.lbl_rec_status.setText('● 录制中')
        self.lbl_rec_status.setStyleSheet(f'color:{RED};font-weight:bold;')
        self._rec_elapsed_timer.start()

    def on_stop_recording(self):
        ok, msg = self.recorder.stop()
        self.log(msg)
        if ok:
            self.btn_stop_rec.setEnabled(False)
            self.lbl_rec_status.setText('正在保存…')

    def _update_rec_elapsed(self):
        if self.recorder.is_recording():
            self.lbl_rec_time.setText(
                fmt_duration(self.recorder.elapsed()))

    def on_rec_finished(self, summary):
        self._rec_elapsed_timer.stop()
        self.btn_start_rec.setEnabled(True)
        self.btn_stop_rec.setEnabled(False)
        self.btn_browse.setEnabled(True)
        self.edt_dir.setEnabled(True)
        self.edt_name.setEnabled(True)
        self.lbl_rec_status.setText('录制完成' if summary.get('exit_code') == 0
                                    else '录制异常结束')
        self.lbl_rec_status.setStyleSheet(
            f'color:{GREEN if summary.get("exit_code") == 0 else ORANGE};')
        self._show_summary(summary)

    def _show_summary(self, s):
        rows = []
        rows.append(('数据集名称', s.get('name', '—')))
        rows.append(('保存路径', s.get('path', '—')))
        rows.append(('开始时间', s.get('start_time') or '—'))
        rows.append(('结束时间', s.get('end_time') or '—'))
        rows.append(('时长', fmt_duration(s.get('duration_sec', 0))))
        rows.append(('消息总数', str(s.get('message_count', 0))))
        rows.append(('数据大小', s.get('size_human', '—')))
        if s.get('topics'):
            topic_txt = '\n'.join(
                f"{t['name']}  ({t['type']})  —  {t['count']} 条消息"
                for t in s['topics'])
            rows.append(('话题明细', topic_txt))
        if s.get('files'):
            rows.append(('文件', '\n'.join(s['files'])))
        if s.get('error'):
            rows.append(('错误', s['error']))

        self.summary_table.setRowCount(len(rows))
        for i, (k, v) in enumerate(rows):
            ki = QTableWidgetItem(k)
            ki.setFlags(ki.flags() & ~Qt.ItemIsEditable)
            vi = QTableWidgetItem(str(v))
            vi.setFlags(vi.flags() & ~Qt.ItemIsEditable)
            self.summary_table.setItem(i, 0, ki)
            self.summary_table.setItem(i, 1, vi)
        self.summary_table.resizeRowsToContents()
        self.btn_open_dir.setEnabled(bool(s.get('path')))
        if s.get('error'):
            self.log(f'摘要异常: {s["error"]}', color=ORANGE)
        else:
            self.log(f'数据集已保存: {s.get("path")} '
                     f'({s.get("size_human")}, {s.get("message_count")} 条消息)')

    def on_open_bag_dir(self):
        if self._last_bag_path:
            QDesktopServices.openUrl(QUrl.fromLocalFile(self._last_bag_path))

    # ------------------------------------------------------------------- 日志
    def log(self, msg, color=None):
        ts = datetime.now().strftime('%H:%M:%S')
        self.log_view.appendPlainText(f'[{ts}] {msg}')

    def closeEvent(self, event):
        if self.recorder.is_recording():
            self.recorder.stop()
        self.poller.stop()
        self.ros.stop_ros()
        super().closeEvent(event)
