"""IMU 历史曲线小部件:绘制加速度/角速度模长随时间变化。"""

import math
from collections import deque

from PyQt5.QtCore import QPointF
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import QWidget

HISTORY_LEN = 300


class ImuPlotWidget(QWidget):

    def __init__(self, parent=None):
        super().__init__(parent)
        self._acc = deque(maxlen=HISTORY_LEN)
        self._gyro = deque(maxlen=HISTORY_LEN)
        self.setMinimumHeight(110)
        self.setAutoFillBackground(True)
        p = self.palette()
        p.setColor(self.backgroundRole(), QColor(25, 25, 25))
        self.setPalette(p)

    def add_sample(self, acc_norm, gyro_norm):
        self._acc.append(acc_norm)
        self._gyro.append(gyro_norm)
        self.update()

    def clear(self):
        self._acc.clear()
        self._gyro.clear()
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        painter.fillRect(self.rect(), QColor(25, 25, 25))

        max_val = 1.0
        for series in (self._acc, self._gyro):
            for v in series:
                if v > max_val:
                    max_val = v
        max_val *= 1.1

        # 网格
        painter.setPen(QPen(QColor(60, 60, 60), 1))
        for i in range(1, 4):
            y = h * i / 4
            painter.drawLine(0, int(y), w, int(y))

        self._draw_series(painter, self._acc, QColor(61, 174, 233), w, h, max_val)
        self._draw_series(painter, self._gyro, QColor(239, 83, 80), w, h, max_val)

        painter.setPen(QColor(180, 180, 180))
        painter.drawText(6, 14, f'max {max_val:.2f}')
        painter.end()

    def _draw_series(self, painter, series, color, w, h, max_val):
        if len(series) < 2:
            return
        painter.setPen(QPen(color, 1.6))
        step = w / (series.maxlen - 1)
        points = []
        for i, v in enumerate(series):
            x = w - (len(series) - 1 - i) * step
            y = h - (v / max_val) * (h - 6) - 3
            points.append(QPointF(x, y))
        for a, b in zip(points, points[1:]):
            painter.drawLine(a, b)


def norm3(x, y, z):
    return math.sqrt(x * x + y * y + z * z)
