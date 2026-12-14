"""색과 스타일. 화면 전체의 색은 여기서만 바꾼다."""
BG, CARD, LINE, TRACK = '#17191b', '#202427', '#33393d', '#33393d'
TEXT, SUB, DIM = '#eceff0', '#aab3b9', '#97a1a7'
OK, WARN, STOP, INFO = '#5fd376', '#e0a020', '#ff7374', '#9cc7ff'
BLUE, PINK, YELLOW, REAL = '#338ced', '#e24d8b', '#f2a600', '#ffb27a'
AX_X, AX_Y, AX_Z = '#eb5a5b', '#2fbf4a', '#4f8dff'

GRADE = {'ok': OK, 'warn': WARN, 'stop': STOP, 'unknown': WARN, 'lost': DIM}

QSS = f'''
* {{ font-family: "Noto Sans CJK KR"; font-size: 14px; color: {TEXT}; }}
QMainWindow, QWidget#root {{ background: {BG}; }}
QLabel {{ background: transparent; }}
QWidget#header {{ background: {CARD}; border-bottom: 1px solid {LINE}; }}
QFrame#panel {{ background: {CARD}; border: 1px solid {LINE}; border-radius: 6px; }}
QFrame#panel[alert="true"] {{ border: 2px solid #c62f30; }}
QLabel#title {{ font-size: 16px; font-weight: 700; }}
QLabel#note {{ font-size: 13px; color: {DIM}; }}
QLabel#sub {{ color: {SUB}; }}
QLabel#big {{ font-size: 26px; font-weight: 700; }}
QFrame#rule {{ background: {LINE}; max-height: 1px; min-height: 1px; border: none; }}
QPushButton {{ background: {CARD}; border: 1px solid #454d53; border-radius: 4px; padding: 5px 12px; }}
QPushButton:hover {{ border-color: #8b959b; }}
QPushButton:focus {{ border-color: {INFO}; }}
QPushButton:checked {{ background: #39424a; border-color: #8b959b; }}
QPushButton[toggle="true"]:!checked {{ color: {DIM}; }}
QPushButton::menu-indicator {{ width: 0; }}
QPushButton#rec[on="true"] {{ background: #8f2425; border-color: #c62f30; font-weight: 700; }}
QPushButton#estop {{ background: #b82324; border: 2px solid #ff7374; color: #ffffff; font-weight: 700; padding: 5px 16px; }}
QPushButton#estop:hover {{ background: #d42b2d; border-color: #ffffff; }}
QPushButton#estop:pressed {{ background: #8a1617; }}
QPushButton#estop:disabled {{ background: #2c2526; border: 1px solid #4e3b3c; color: {DIM}; }}
QLineEdit, QComboBox, QDoubleSpinBox {{ background: {BG}; border: 1px solid #454d53; border-radius: 4px; padding: 3px 6px; }}
QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus {{ border-color: {INFO}; }}
QComboBox QAbstractItemView {{ background: {CARD}; border: 1px solid #454d53; selection-background-color: #39424a; }}
QTabWidget::pane {{ border: 1px solid {LINE}; border-radius: 4px; padding: 4px; }}
QTabBar::tab {{ background: {BG}; border: 1px solid {LINE}; padding: 4px 12px; margin-right: 2px; border-top-left-radius: 4px; border-top-right-radius: 4px; color: {SUB}; }}
QTabBar::tab:selected {{ background: #31383e; color: {TEXT}; font-weight: 700; }}
QMenu {{ background: {CARD}; border: 1px solid #454d53; }}
QMenu::item {{ padding: 6px 24px; }}
QMenu::item:selected {{ background: #39424a; }}
QScrollArea, QScrollArea > QWidget > QWidget {{ background: transparent; border: none; }}
'''
