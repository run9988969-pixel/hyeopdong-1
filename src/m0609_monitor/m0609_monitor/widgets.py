"""패널에서 쓰는 작은 부품: 가로 막대, 시간 그래프, 라벨"""
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QFrame, QLabel, QSizePolicy, QWidget

from . import theme


def label(text='', name=None, color=None, align=None):
    w = QLabel(text)
    if name:
        w.setObjectName(name)
    if color:
        w.setStyleSheet(f'color: {color};')
    if align:
        w.setAlignment(align)
    return w


def value(text='', width=None):
    w = label(text, align=Qt.AlignRight | Qt.AlignVCenter)
    if width:
        w.setFixedWidth(width)
    return w


def rule():
    f = QFrame()
    f.setObjectName('rule')
    return f


def set_color(w, color):
    """색이 바뀔 때만 스타일을 다시 적용한다"""
    if w.property('_color') != color:
        w.setProperty('_color', color)
        w.setStyleSheet(f'color: {color};')


class Bar(QWidget):
    """0~1(한쪽) 또는 -1~1(centered=True, 가운데 기준) 막대"""

    def __init__(self, color=theme.BLUE, centered=False):
        super().__init__()
        self.color, self.centered, self.v = color, centered, 0.0
        self.setFixedHeight(10)
        self.setMinimumWidth(60)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def set(self, v, color=None):
        self.v, self.color = v, color or self.color
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        w, h = self.width(), self.height()
        p.setBrush(QColor(theme.TRACK))
        p.drawRoundedRect(QRectF(0, 0, w, h), 3, 3)
        p.setBrush(QColor(self.color))
        if self.centered:
            v = max(-1.0, min(1.0, self.v))
            p.drawRoundedRect(QRectF(w / 2 + min(0, v) * w / 2, 0, abs(v) * w / 2, h), 2, 2)
            p.fillRect(QRectF(w / 2 - 0.5, 0, 1, h), QColor('#8b959b'))
        else:
            p.drawRoundedRect(QRectF(0, 0, max(0.0, min(1.0, self.v)) * w, h), 2, 2)


class TimeChart(QWidget):
    """최근 span초의 값 하나를 선으로 그린다. 값이 gap초 이상 비면 선을 끊는다."""

    def __init__(self, color, span=30.0, limit=None, limit_text='', floor_max=20.0, gap=1.0):
        super().__init__()
        self.color, self.span, self.limit, self.limit_text = color, span, limit, limit_text
        self.floor_max, self.gap = floor_max, gap
        self.points, self.now = [], 0.0
        self.setMinimumSize(260, 120)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set(self, points, now):
        self.points, self.now = points, now
        self.update()

    def _top(self):
        m = max([v for _, v in self.points] + [self.floor_max, (self.limit or 0) * 1.3])
        for step in (5, 10, 20, 50, 100, 200, 500, 1000):
            if m <= step * 4:
                return step * int(-(-m // step)), step
        return m, m

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        font = QFont(p.font())
        font.setPixelSize(12)
        p.setFont(font)
        L, R, T, B = 36.0, self.width() - 10.0, 8.0, self.height() - 22.0
        top, step = self._top()

        def X(t):
            return R - (self.now - t) / self.span * (R - L)

        def Y(v):
            return B - v / top * (B - T)

        v = 0
        while v <= top:
            p.setPen(QColor(theme.LINE))
            p.drawLine(QPointF(L, Y(v)), QPointF(R, Y(v)))
            p.setPen(QColor(theme.DIM))
            p.drawText(QRectF(0, Y(v) - 8, L - 6, 16), Qt.AlignRight | Qt.AlignVCenter, f'{v:g}')
            v += step
        for text, x, a in ((f'{self.span:.0f}초 전', L, Qt.AlignLeft), (f'{self.span / 2:.0f}초 전', (L + R) / 2 - 50, Qt.AlignHCenter),
                           ('현재', R - 100, Qt.AlignRight)):
            p.drawText(QRectF(x, B + 4, 100, 16), a, text)
        if self.limit:
            pen = QPen(QColor('#eb6263'), 1.5)
            pen.setDashPattern([4, 3])
            p.setPen(pen)
            p.drawLine(QPointF(L, Y(self.limit)), QPointF(R, Y(self.limit)))
            p.setPen(QColor('#f0a3a3'))
            p.drawText(QPointF(L + 6, Y(self.limit) - 5), self.limit_text)
        p.setClipRect(QRectF(L, 0, R - L + 8, self.height()))
        p.setPen(QPen(QColor(self.color), 2, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        run, last = [], None
        for t, v in self.points:
            if last is not None and t - last > self.gap:
                p.drawPolyline(QPolygonF(run))
                run = []
            run.append(QPointF(X(t), Y(v)))
            last = t
        if run:
            p.drawPolyline(QPolygonF(run))
            if self.now - last < self.gap:
                p.setBrush(QColor(self.color))
                p.setPen(QPen(QColor(theme.CARD), 2))
                p.drawEllipse(run[-1], 5, 5)
