"""stereo_ui 无硬件端到端冒烟测试(QT_QPA_PLATFORM=offscreen)。

流程:
1. 等待 /cam0 /cam1 /imu0 数据流入,校验 FPS 标签更新
2. 校验状态轮询(数据发布为绿色)
3. 开始录制 4 秒 -> 停止 -> 等待摘要
4. 校验摘要表内容、磁盘上的 rosbag 文件
5. 校验"清除 ROS 节点"不崩溃
退出码 0 = 全部通过。
"""

import os
import sys
import time
import traceback
import faulthandler

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

faulthandler.dump_traceback_later(90, exit=True)

from PyQt5.QtWidgets import QApplication  # noqa: E402
from PyQt5.QtCore import QEventLoop  # noqa: E402

from stereo_ui.main_window import MainWindow  # noqa: E402

app = None


def pump(ms=50):
    """处理事件队列最多 ms 毫秒,保证在事件洪泛下也能推进。"""
    app.processEvents(QEventLoop.AllEvents, ms)

win = None
app = None


def cleanup():
    global win
    if win is not None:
        try:
            if win.recorder.is_recording():
                win.recorder.stop()
                time.sleep(2)
            win.poller.stop()
            win.ros.stop_ros()
        except Exception:
            traceback.print_exc()
        win = None


def fail(msg):
    print(f'[FAIL] {msg}')
    cleanup()
    sys.exit(1)


def main():
    global app, win
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    time.sleep(0.2)
    pump()

    print('[1/5] 等待图像/IMU 数据流入 (4s)…')
    deadline = time.time() + 4.0
    while time.time() < deadline:
        pump()
        time.sleep(0.05)
    fps0 = win.lbl_fps0.text()
    print('    左目:', fps0, '| 右目:', win.lbl_fps1.text(),
          '| IMU:', win.vals['hz'].text())
    if fps0 == '左目 FPS: 0.0':
        fail('未收到 /cam0 图像')
    if 'Hz' not in win.vals['hz'].text():
        fail('未收到 /imu0 数据')

    print('[2/5] 检查状态轮询…')
    time.sleep(1.2)
    pump()
    if '未就绪' in win.lbl_pub.text():
        fail(f'数据发布状态异常: {win.lbl_pub.text()}')
    print('   ', win.lbl_pub.text())

    print('[3/5] 录制 4 秒…')
    win.edt_dir.setText('/tmp/stereo_ui_test_datasets')
    win.on_start_recording()
    if not win.recorder.is_recording():
        fail('录制未启动')
    time.sleep(4.0)
    t0 = time.time()
    while win.recorder.is_recording() and time.time() - t0 < 5:
        pump()
        time.sleep(0.1)
    win.on_stop_recording()
    t0 = time.time()
    while win.recorder.is_recording() and time.time() - t0 < 15:
        pump()
        time.sleep(0.1)
    if win.recorder.is_recording():
        fail('录制无法在超时内停止')

    print('[4/5] 校验摘要…')
    deadline = time.time() + 8
    while (win.summary_table.rowCount() == 0
           or win.summary_table.item(0, 1) is None) and time.time() < deadline:
        pump()
        time.sleep(0.1)
    if win.summary_table.rowCount() == 0:
        fail('摘要表为空')
    summary = {}
    for r in range(win.summary_table.rowCount()):
        summary[win.summary_table.item(r, 0).text()] = \
            win.summary_table.item(r, 1).text()
    for k, v in summary.items():
        print(f'    {k}: {str(v)[:80]}')
    bag_path = summary.get('保存路径', '')
    if not bag_path or not os.path.isdir(bag_path):
        fail('bag 目录不存在')
    if int(summary.get('消息总数', '0')) <= 0:
        fail('消息总数为 0')

    print('[5/5] 测试环境清理…')
    win.on_reset_env()
    pump()
    time.sleep(1.0)
    pump()
    if win.ros.driver_running():
        fail('驱动清理后仍在运行')

    print('[PASS] 端到端冒烟测试全部通过')
    print(f'       测试数据集: {bag_path}')
    win.close()
    cleanup()
    sys.exit(0)


if __name__ == '__main__':
    main()
