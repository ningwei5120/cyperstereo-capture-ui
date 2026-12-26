"""ROS 2 管理层:rclpy 后台线程、相机 USB 检测、驱动进程启停、话题订阅。

设计要点:
- rclpy 在本进程的独立线程中 spin,图像/IMU 回调通过 Qt 信号转发到 GUI 线程。
- 驱动(data_cap)作为子进程启动,输出实时抓取到日志区。
- 相机连接状态通过 /sys/bus/usb/devices 扫描 VID/PID(04b4:00f9)判定。
"""

import os
import signal
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, Imu
from cv_bridge import CvBridge
import cv2

from PyQt5.QtCore import QObject, pyqtSignal, QTimer
from PyQt5.QtGui import QImage

# Cyperstereo FX3 UVC 相机
CAMERA_VID = '04b4'
CAMERA_PID = '00f9'

TOPIC_CAM0 = '/cam0/image_raw'
TOPIC_CAM1 = '/cam1/image_raw'
TOPIC_CAM2 = '/cam2/image_raw'
TOPIC_CAM3 = '/cam3/image_raw'
TOPIC_IMU = '/imu0'
IMAGE_TOPICS = [TOPIC_CAM0, TOPIC_CAM1, TOPIC_CAM2, TOPIC_CAM3]


def camera_usb_present(vid=CAMERA_VID, pid=CAMERA_PID):
    """扫描 sysfs 判断 Cyperstereo 相机是否接入。"""
    base = Path('/sys/bus/usb/devices')
    try:
        for dev in base.iterdir():
            vf = dev / 'idVendor'
            pf = dev / 'idProduct'
            if vf.is_file() and pf.is_file():
                if (vf.read_text().strip().lower() == vid
                        and pf.read_text().strip().lower() == pid):
                    return True
    except (OSError, PermissionError):
        pass
    return False


def find_sdk_install():
    """定位 CyperstereoSDK 驱动工作空间的 install 目录。

    查找顺序:
    1. 环境变量 CYPERSTEREO_SDK_INSTALL
    2. 从本文件向上逐层目录(及其父目录)查找 CyperstereoSDK/ros2/install
    """
    env = os.environ.get('CYPERSTEREO_SDK_INSTALL')
    if env and Path(env, 'setup.bash').is_file():
        return env
    here = Path(__file__).resolve()
    dirs = [here] + list(here.parents)
    for d in dirs:
        for cand in (d / 'CyperstereoSDK' / 'ros2' / 'install',
                     d.parent / 'CyperstereoSDK' / 'ros2' / 'install'):
            if (cand / 'setup.bash').is_file():
                return str(cand)
    return None


class _SubscriberNode(Node):

    def __init__(self, manager):
        super().__init__('stereo_ui_node')
        self._mgr = manager
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=4,
        )
        self.create_subscription(Image, TOPIC_CAM0,
                                 lambda m: self._mgr._on_image(0, m), qos)
        self.create_subscription(Image, TOPIC_CAM1,
                                 lambda m: self._mgr._on_image(1, m), qos)
        # 四目机型额外检测 cam2/cam3 的数据流(不做图像转换,只记时间)
        self.create_subscription(Image, TOPIC_CAM2,
                                 lambda m: self._mgr._on_frame_activity(2), qos)
        self.create_subscription(Image, TOPIC_CAM3,
                                 lambda m: self._mgr._on_frame_activity(3), qos)
        self.create_subscription(Imu, TOPIC_IMU,
                                 self._mgr._on_imu,
                                 QoSProfile(
                                     reliability=ReliabilityPolicy.BEST_EFFORT,
                                     history=HistoryPolicy.KEEP_LAST,
                                     depth=50,
                                 ))


def ros_image_to_qimage(bridge, msg):
    """Image msg → QImage(RGB888),失败返回 None。"""
    try:
        cv_img = bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
    except Exception:  # noqa: BLE001
        return None
    if cv_img.ndim == 2:
        cv_img = cv2.cvtColor(cv_img, cv2.COLOR_GRAY2RGB)
    elif cv_img.shape[2] == 3:
        cv_img = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
    h, w = cv_img.shape[:2]
    return QImage(cv_img.data, w, h, w * 3, QImage.Format_RGB888).copy()


class RosManager(QObject):
    """GUI 与 ROS 2 之间的桥。"""

    sig_image = pyqtSignal(int, QImage, float)          # cam, frame, fps
    sig_imu = pyqtSignal(float, float, float,           # acc_x/y/z
                         float, float, float,           # gyro_x/y/z
                         float, float)                  # stamp, hz
    sig_status = pyqtSignal(dict)                        # 轮询状态字典
    sig_log = pyqtSignal(str)
    sig_driver_proc = pyqtSignal(bool, str)              # running, msg

    def __init__(self, parent=None):
        super().__init__(parent)
        self._bridge = CvBridge()
        self._node = None
        self._spin_thread = None
        self._stop_spin = threading.Event()
        self._driver_proc = None
        self._driver_thread = None
        self._fps = {0: 0.0, 1: 0.0}
        self._fps_cnt = {0: 0, 1: 0}
        self._fps_ts = time.monotonic()
        self._imu_cnt = 0
        self._imu_ts = time.monotonic()
        self._imu_hz = 0.0
        self._imu_stamps = deque(maxlen=2000)
        self._lock = threading.Lock()
        # 各话题最近一次收到数据的单调时钟时间(判定"真实在发数据")
        self._last_data = {TOPIC_CAM0: 0.0, TOPIC_CAM1: 0.0,
                           TOPIC_CAM2: 0.0, TOPIC_CAM3: 0.0,
                           TOPIC_IMU: 0.0}

    # ------------------------------------------------------------------ rclpy
    def start_ros(self):
        if self._node is not None:
            return
        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = _SubscriberNode(self)
        self._stop_spin.clear()
        self._spin_thread = threading.Thread(
            target=self._spin_loop, daemon=True, name='rclpy-spin')
        self._spin_thread.start()
        self.sig_log.emit('rclpy 已初始化,节点 stereo_ui_node 运行中')

    def _spin_loop(self):
        while not self._stop_spin.is_set() and rclpy.ok():
            rclpy.spin_once(self._node, timeout_sec=0.1)

    def stop_ros(self):
        self.stop_driver()
        self._stop_spin.set()
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=2.0)
            self._spin_thread = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None

    # -------------------------------------------------------------- callbacks
    def _on_frame_activity(self, cam):
        if 0 <= cam < len(IMAGE_TOPICS):
            with self._lock:
                self._last_data[IMAGE_TOPICS[cam]] = time.monotonic()

    def active_topics(self, stale=3.0):
        """最近 stale 秒内真实收到过数据的话题列表。"""
        now = time.monotonic()
        with self._lock:
            return [t for t, ts in self._last_data.items()
                    if ts > 0 and now - ts < stale]

    def _on_image(self, cam, msg):
        topic = IMAGE_TOPICS[cam] if cam < len(IMAGE_TOPICS) else None
        if topic is not None:
            with self._lock:
                self._last_data[topic] = time.monotonic()
        qimg = ros_image_to_qimage(self._bridge, msg)
        if qimg is None:
            self.sig_log.emit('图像转换失败')
            return

        now = time.monotonic()
        with self._lock:
            self._fps_cnt[cam] += 1
            if now - self._fps_ts >= 1.0:
                for c in self._fps_cnt:
                    self._fps[c] = self._fps_cnt[c] / (now - self._fps_ts)
                    self._fps_cnt[c] = 0
                self._fps_ts = now
            fps = self._fps[cam]
        self.sig_image.emit(cam, qimg, fps)

    def _on_imu(self, msg):
        now = time.monotonic()
        with self._lock:
            self._last_data[TOPIC_IMU] = now
            # 3s 滑动窗口估计频率,平滑突发式传输带来的读数波动
            self._imu_stamps.append(now)
            while self._imu_stamps and now - self._imu_stamps[0] > 3.0:
                self._imu_stamps.popleft()
            if now - self._imu_ts >= 0.5 and len(self._imu_stamps) > 1:
                self._imu_hz = (len(self._imu_stamps) - 1) / \
                    (self._imu_stamps[-1] - self._imu_stamps[0])
                self._imu_ts = now
            hz = self._imu_hz
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.sig_imu.emit(
            msg.linear_acceleration.x, msg.linear_acceleration.y,
            msg.linear_acceleration.z,
            msg.angular_velocity.x, msg.angular_velocity.y,
            msg.angular_velocity.z,
            stamp, hz)

    # ------------------------------------------------------------------ 状态
    def topic_publishers(self, topic):
        if self._node is None:
            return 0
        try:
            return self._node.count_publishers(topic)
        except Exception:  # noqa: BLE001
            return 0

    def publishing_image_topics(self):
        return [t for t in IMAGE_TOPICS if self.topic_publishers(t) > 0]

    def poll_status(self):
        """供 UI 定时轮询的完整状态。"""
        proc_running = self._driver_proc is not None and \
            self._driver_proc.poll() is None
        pubs = {t: self.topic_publishers(t) for t in IMAGE_TOPICS + [TOPIC_IMU]}
        return {
            'usb': camera_usb_present(),
            'driver_proc': proc_running,
            'publishers': pubs,
            'active': self.active_topics(),
            'sdk_install': find_sdk_install(),
        }

    # ------------------------------------------------------------------ 驱动
    def start_driver(self):
        if self._driver_proc is not None and self._driver_proc.poll() is None:
            self.sig_log.emit('驱动进程已在运行')
            return False
        sdk = find_sdk_install()
        if sdk is None:
            self.sig_log.emit(
                '未找到 CyperstereoSDK 驱动工作空间,请设置 CYPERSTEREO_SDK_INSTALL')
            self.sig_driver_proc.emit(False, '驱动工作空间未找到')
            return False
        cmd = (
            'source /opt/ros/humble/setup.bash && '
            f'source {sdk}/setup.bash && '
            'exec ros2 run data_cap capture_image_imu'
        )
        self._driver_proc = subprocess.Popen(
            ['bash', '-lc', cmd],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            preexec_fn=os.setsid,
        )
        self._driver_thread = threading.Thread(
            target=self._drain_driver_output, daemon=True)
        self._driver_thread.start()
        self.sig_log.emit(f'驱动进程已启动 (pid={self._driver_proc.pid})')
        self.sig_driver_proc.emit(True, '驱动启动中…')
        return True

    def _drain_driver_output(self):
        proc = self._driver_proc
        if proc is None or proc.stdout is None:
            return
        for line in proc.stdout:
            self.sig_log.emit(f'[驱动] {line.rstrip()}')

    def stop_driver(self):
        proc = self._driver_proc
        if proc is None:
            return
        if proc.poll() is None:
            self.sig_log.emit('正在停止驱动进程…')
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=8)
            except (ProcessLookupError, PermissionError):
                pass
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait(timeout=3)
                except Exception:  # noqa: BLE001
                    pass
        self.sig_log.emit(f'驱动进程已退出 (code={proc.returncode})')
        self._driver_proc = None
        self.sig_driver_proc.emit(False, '驱动已停止')

    def driver_running(self):
        return (self._driver_proc is not None
                and self._driver_proc.poll() is None)


class StatusPoller(QObject):
    """1 Hz 状态轮询,合并 USB/驱动/话题信息发回主窗口。"""

    sig_status = pyqtSignal(dict)

    def __init__(self, manager, parent=None):
        super().__init__(parent)
        self._mgr = manager
        self._timer = QTimer(self)
        self._timer.setInterval(1000)
        self._timer.timeout.connect(self._tick)

    def start(self):
        self._timer.start()
        self._tick()

    def stop(self):
        self._timer.stop()

    def _tick(self):
        self.sig_status.emit(self._mgr.poll_status())
