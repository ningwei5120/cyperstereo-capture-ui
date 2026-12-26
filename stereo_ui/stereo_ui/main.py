"""stereo_ui 入口:启动 PyQt5 应用。"""

import sys

import rclpy
from PyQt5.QtWidgets import QApplication

from .main_window import MainWindow


def main():
    app = QApplication(sys.argv)
    app.setApplicationName('stereo_ui')
    app.setStyle('Fusion')
    window = MainWindow()
    window.show()
    try:
        code = app.exec_()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
