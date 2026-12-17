#!/usr/bin/env python3
"""PySide6-interface voor Dammen 10x10 op de xArm."""

import threading

from PySide6.QtCore import QObject, QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPen, QRadialGradient
from PySide6.QtWidgets import (QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel,
                               QMainWindow, QPushButton, QStackedWidget, QVBoxLayout, QWidget)

from test_gui import (AUTEURS, AUTO_CONNECT, COPYRIGHT_HOUDER, COPYRIGHT_JAAR,
                      DIFFICULTIES, FILES, LICENSE_INFO, MODES, N, ROBOT_IP,
                      GameSession, RobotController, ros_to_game_rc)

THEME = {
    "bg": "#ece6d8",
    "surface": "#f8f4ea",
    "surface2": "#e4dcc9",
    "border": "#cdc3ac",
    "text": "#2a2823",
    "muted": "#7b7566",
    "accent": "#1f3a2e",
    "accent_hover": "#2c5441",
    "success": "#4a7c59",
    "warning": "#b0802f",
    "danger": "#8c2f2a",
    "board_light": "#e9d9b8",
    "board_dark": "#8a5a3a",
    "gold": "#b8934f",
}

T = THEME
SERIF = '"Georgia","Palatino Linotype","Book Antiqua","DejaVu Serif",serif'
CREAM = "#f3ecd9"


def build_stylesheet(t) -> str:
    return f"""
    * {{ color: {t['text']}; font-size: 14px; }}
    QMainWindow, QWidget#screen {{ background: {t['bg']}; }}
    QLabel {{ background: transparent; }}

    QFrame#header {{ background: {t['accent']}; border-bottom: 3px solid {t['gold']}; }}
    QLabel#brand {{ color: {CREAM}; font-family: {SERIF}; font-size: 20px; font-weight: 700; }}
    QLabel#crumb {{ color: #b9c4b6; font-size: 14px; }}
    QFrame#vsep {{ background: #4d6a5b; }}

    QFrame#footerBar {{ background: {t['surface2']}; border-top: 1px solid {t['border']}; }}
    QLabel#footerNote {{ color: {t['muted']}; font-size: 12px; }}

    QFrame#hero {{ background: {t['accent']}; }}
    QLabel#heroTitle {{ color: {CREAM}; font-family: {SERIF}; font-size: 48px; font-weight: 700; }}
    QLabel#heroSub {{ color: {t['gold']}; font-size: 15px; }}
    QLabel#heroNote {{ color: #8ea596; font-size: 12px; }}

    QLabel#title {{ font-family: {SERIF}; font-size: 30px; font-weight: 700; }}
    QLabel#h2 {{ font-family: {SERIF}; font-size: 20px; font-weight: 700; }}
    QLabel#subtitle {{ color: {t['muted']}; font-size: 15px; }}
    QLabel[muted="true"] {{ color: {t['muted']}; }}
    QLabel#section {{ color: {t['muted']}; font-size: 11px; font-weight: 700; }}
    QLabel#turn {{ font-family: {SERIF}; font-size: 20px; font-weight: 700; }}
    QLabel#rowNum {{ color: {t['gold']}; font-family: {SERIF}; font-size: 26px; font-weight: 700; }}
    QLabel#rowTitle {{ font-family: {SERIF}; font-size: 18px; font-weight: 700; }}
    QLabel#rowDesc {{ color: {t['muted']}; }}
    QLabel#rowExtra {{ color: {t['gold']}; font-size: 18px; }}
    QLabel#playerName {{ font-weight: 700; font-size: 15px; }}

    QFrame#panel {{ background: {t['surface']}; border: 1px solid {t['border']}; border-radius: 3px; }}
    QFrame#sep {{ background: {t['border']}; }}
    QFrame#playerRow {{ border: 1px solid transparent; border-left: 4px solid transparent; border-radius: 3px; }}
    QFrame#playerRow[active="true"] {{ background: #efe6d0; border-left: 4px solid {t['gold']}; }}

    QPushButton {{ background: {t['surface']}; border: 1px solid {t['border']}; border-radius: 3px; padding: 7px 18px; }}
    QPushButton:hover {{ border-color: {t['accent']}; }}
    QPushButton[kind="primary"] {{ background: {t['accent']}; border-color: {t['accent']}; color: {CREAM}; }}
    QPushButton[kind="primary"]:hover {{ background: {t['accent_hover']}; }}
    QPushButton[kind="danger"] {{ color: {t['danger']}; }}
    QPushButton[kind="danger"]:hover {{ border-color: {t['danger']}; background: #f4e3df; }}
    QPushButton[kind="ghost"] {{ background: transparent; border: 1px solid #6f8a7b; color: {CREAM}; padding: 4px 14px; }}
    QPushButton[kind="ghost"]:hover {{ border-color: {CREAM}; }}
    QPushButton[kind="ghost"]:disabled {{ color: #8ea596; border-color: #4d6a5b; background: transparent; }}
    QPushButton[kind="row"] {{ background: {t['surface']}; border: 1px solid {t['border']};
                              border-left: 4px solid {t['border']}; text-align: left; padding: 0; }}
    QPushButton[kind="row"]:hover {{ background: #fffdf6; border-color: {t['gold']}; border-left: 4px solid {t['gold']}; }}
    QPushButton:disabled {{ color: {t['muted']}; border-color: {t['border']}; background: {t['bg']}; }}

    QComboBox {{ background: {t['surface']}; border: 1px solid {t['border']}; border-radius: 3px;
                 padding: 5px 10px; min-width: 60px; }}
    QComboBox QAbstractItemView {{ background: {t['surface']}; selection-background-color: {t['accent']};
                                   selection-color: {CREAM}; }}
    """


def make_button(text, kind="secondary", slot=None, height=38) -> QPushButton:
    b = QPushButton(text)
    b.setProperty("kind", kind)
    b.setCursor(Qt.PointingHandCursor)
    b.setMinimumHeight(height)
    if slot:
        b.clicked.connect(slot)
    return b


def set_prop(widget, name, value):
    widget.setProperty(name, value)
    widget.style().unpolish(widget)
    widget.style().polish(widget)


def clear_layout(layout):
    while layout.count():
        w = layout.takeAt(0).widget()
        if w:
            w.deleteLater()


def hline():
    f = QFrame()
    f.setObjectName("sep")
    f.setFixedHeight(1)
    return f


class Background(QObject):
    done = Signal(object, object)

    def run(self, fn, *args):
        def work():
            try:
                res, err = fn(*args), None
            except Exception as e:
                res, err = None, e
            self.done.emit(res, err)
        threading.Thread(target=work, daemon=True).start()


def draw_piece(p, cx, cy, r, dark, king=False):
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(0, 0, 0, 55))
    p.drawEllipse(QPointF(cx + r * .03, cy + r * .10), r, r)
    g = QRadialGradient(QPointF(cx - r * .25, cy - r * .3), r * 1.25)
    if dark:
        g.setColorAt(0, QColor("#4a423b"))
        g.setColorAt(1, QColor("#1d1916"))
        rim, ring = "#100d0b", "#5c534a"
    else:
        g.setColorAt(0, QColor("#fffaf0"))
        g.setColorAt(1, QColor("#d9ceb4"))
        rim, ring = "#a89a7c", "#c2b595"
    p.setPen(QPen(QColor(rim), 1.5))
    p.setBrush(QBrush(g))
    p.drawEllipse(QPointF(cx, cy), r, r)
    p.setBrush(Qt.NoBrush)
    p.setPen(QPen(QColor(ring), 1.2))
    p.drawEllipse(QPointF(cx, cy), r * .72, r * .72)
    if king:
        p.setPen(QPen(QColor(T["gold"]), max(2.0, r * .14)))
        p.drawEllipse(QPointF(cx, cy), r * .42, r * .42)


class PieceSwatch(QWidget):
    def __init__(self, dark, size=34):
        super().__init__()
        self.dark = dark
        self.setFixedSize(size, size)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        draw_piece(p, self.width() / 2, self.height() / 2, self.width() / 2 - 3, self.dark)


class BoardEmblem(QWidget):
    def __init__(self, size=290):
        super().__init__()
        self.setFixedSize(size, size)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        sq = (self.width() - 16) / N
        o = 8
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#4a2f1b"))
        p.drawRect(0, 0, self.width(), self.height())
        for r in range(N):
            for c in range(N):
                dark = (r + c) % 2 == 1
                p.setBrush(QColor(T["board_dark"] if dark else T["board_light"]))
                p.drawRect(QRectF(o + c * sq, o + r * sq, sq, sq))
                if dark and (r < 4 or r > 5):
                    draw_piece(p, o + (c + .5) * sq, o + (r + .5) * sq, sq * .36, r < 4)


class BoardWidget(QWidget):
    square_clicked = Signal(int, int)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(480, 480)
        self.matrix = None
        self.selected = None
        self.targets = []
        self.last_move = None
        self.interactive = False
        self.to_rc = None

    def set_state(self, matrix, selected, targets, last_move, interactive):
        self.matrix, self.selected, self.targets = matrix, selected, targets
        self.last_move, self.interactive = last_move, interactive
        self.update()

    def _geom(self):
        m = 36
        side = min(self.width(), self.height())
        return (self.width() - side) / 2 + m, (self.height() - side) / 2 + m, (side - 2 * m) / N

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        ox, oy, sq = self._geom()

        p.setPen(QPen(QColor("#4a2f1b"), 14))
        p.setBrush(Qt.NoBrush)
        p.drawRect(QRectF(ox - 7, oy - 7, sq * N + 14, sq * N + 14))
        p.setPen(QPen(QColor(T["gold"]), 1))
        p.drawRect(QRectF(ox - .5, oy - .5, sq * N + 1, sq * N + 1))

        for row in range(N):
            for col in range(N):
                rect = QRectF(ox + col * sq, oy + (N - 1 - row) * sq, sq, sq)
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(T["board_dark"] if (col + row) % 2 == 0 else T["board_light"]))
                p.drawRect(rect)
                if self.last_move and (col, row) in self.last_move:
                    p.setBrush(QColor(244, 214, 117, 80))
                    p.drawRect(rect)
                if self.selected == (col, row):
                    p.setBrush(Qt.NoBrush)
                    p.setPen(QPen(QColor("#f4d675"), 3))
                    p.drawRect(rect.adjusted(2, 2, -2, -2))

        font = QFont(self.font())
        font.setPointSizeF(max(8.0, sq * 0.16))
        p.setFont(font)
        p.setPen(QColor(T["muted"]))
        for i in range(N):
            p.drawText(QRectF(ox + i * sq, oy + N * sq + 10, sq, 20), Qt.AlignCenter, FILES[i])
            p.drawText(QRectF(ox - 32, oy + (N - 1 - i) * sq, 20, sq), Qt.AlignCenter, str(i + 1))

        if self.matrix is not None and self.to_rc:
            for row in range(N):
                for col in range(N):
                    r, c = self.to_rc(col, row)
                    v = self.matrix[r][c]
                    if v:
                        draw_piece(p, ox + (col + .5) * sq, oy + (N - 1 - row + .5) * sq,
                                   sq * 0.39, v > 0, abs(v) == 2)

        p.setPen(Qt.NoPen)
        p.setBrush(QColor(244, 214, 117, 210))
        for col, row in self.targets:
            p.drawEllipse(QPointF(ox + (col + .5) * sq, oy + (N - 1 - row + .5) * sq), sq * .12, sq * .12)

    def mousePressEvent(self, e):
        if not self.interactive or e.button() != Qt.LeftButton:
            return
        ox, oy, sq = self._geom()
        x, y = e.position().x() - ox, e.position().y() - oy
        col, rd = int(x // sq), int(y // sq)
        if 0 <= col < N and 0 <= rd < N:
            self.square_clicked.emit(col, N - 1 - rd)


class RowButton(QPushButton):
    def __init__(self, number, title, desc, extra="›", slot=None):
        super().__init__()
        self.setProperty("kind", "row")
        self.setCursor(Qt.PointingHandCursor)
        self.setMinimumWidth(520)
        self.setMaximumWidth(760)
        self.setFixedHeight(86)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(20, 10, 22, 10)
        lay.setSpacing(18)
        num = QLabel(number)
        num.setObjectName("rowNum")
        num.setFixedWidth(40)
        col = QVBoxLayout()
        col.setSpacing(2)
        col.addStretch()
        for text, name in ((title, "rowTitle"), (desc, "rowDesc")):
            lbl = QLabel(text)
            lbl.setObjectName(name)
            lbl.setWordWrap(True)
            col.addWidget(lbl)
        col.addStretch()
        ex = QLabel(extra)
        ex.setObjectName("rowExtra")
        for w in (num, ex, *[col.itemAt(i).widget() for i in range(col.count()) if col.itemAt(i).widget()]):
            w.setAttribute(Qt.WA_TransparentForMouseEvents)
        lay.addWidget(num)
        lay.addLayout(col, 1)
        lay.addWidget(ex)
        if slot:
            self.clicked.connect(slot)


class StatusLine(QWidget):
    COLORS = {"connected": "#6fbf8a", "connecting": "#e0b050", "error": "#e07a6c", "disconnected": "#a3ab9f"}

    def __init__(self):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        self.dot = QLabel("●")
        self.text = QLabel("")
        self.text.setStyleSheet(f"color: {CREAM};")
        lay.addWidget(self.dot)
        lay.addWidget(self.text)

    def set_state(self, state, text):
        self.dot.setStyleSheet(f"color: {self.COLORS.get(state, '#a3ab9f')}; font-size: 12px;")
        self.text.setText(text if len(text) < 64 else text[:61] + "…")
        self.text.setToolTip(text)


class PlayerRow(QFrame):
    def __init__(self, dark):
        super().__init__()
        self.setObjectName("playerRow")
        lay = QHBoxLayout(self)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(12)
        col = QVBoxLayout()
        col.setSpacing(1)
        self.name = QLabel("")
        self.name.setObjectName("playerName")
        self.info = QLabel("")
        self.info.setProperty("muted", True)
        col.addWidget(self.name)
        col.addWidget(self.info)
        lay.addWidget(PieceSwatch(dark))
        lay.addLayout(col, 1)

    def update_row(self, name, info, active):
        self.name.setText(name)
        self.info.setText(info)
        set_prop(self, "active", active)


class HeroPanel(QFrame):
    def __init__(self):
        super().__init__()
        self.setObjectName("hero")
        self.setFixedWidth(410)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(40, 44, 40, 36)
        lay.setSpacing(6)
        t = QLabel("Dammen")
        t.setObjectName("heroTitle")
        s = QLabel("10×10 · internationale regels")
        s.setObjectName("heroSub")
        lay.addWidget(t)
        lay.addWidget(s)
        lay.addStretch()
        lay.addWidget(BoardEmblem(), alignment=Qt.AlignCenter)
        lay.addStretch()
        n = QLabel("xArm · ROS · Qt")
        n.setObjectName("heroNote")
        lay.addWidget(n)


# =============================== Schermen ===============================
class Screen(QWidget):
    crumb = ""

    def __init__(self, app):
        super().__init__()
        self.app = app
        self.setObjectName("screen")
        self.setAttribute(Qt.WA_StyledBackground, True)

    def on_enter(self, **kwargs):
        pass


def two_column(screen):
    outer = QHBoxLayout(screen)
    outer.setContentsMargins(0, 0, 0, 0)
    outer.setSpacing(0)
    outer.addWidget(HeroPanel())
    right = QVBoxLayout()
    right.setContentsMargins(56, 44, 56, 32)
    right.setSpacing(10)
    outer.addLayout(right, 1)
    return right


class StartScreen(Screen):
    crumb = "Spelmodus"

    def __init__(self, app):
        super().__init__(app)
        right = two_column(self)
        h = QLabel("Kies een spelmodus")
        h.setObjectName("title")
        sub = QLabel("De arm voert alle zetten uit op het fysieke bord.")
        sub.setObjectName("subtitle")
        right.addWidget(h)
        right.addWidget(sub)
        right.addSpacing(18)
        for i, mode in enumerate(MODES, 1):
            right.addWidget(RowButton(f"{i:02d}", mode.title, mode.description, "›",
                                      lambda _=False, m=mode: app.choose_mode(m)))
        right.addStretch(1)
        self.hint = QLabel("")
        self.hint.setProperty("muted", True)
        right.addWidget(self.hint)
        self.footer = QHBoxLayout()
        self.footer.addStretch()
        right.addLayout(self.footer)

        self.add_footer_button("Bordpositie checken", "secondary", lambda: app.show_screen("board_check"))
        self.add_footer_button("Kalibratie", "secondary", lambda: app.show_screen("calibration"))
        self.add_footer_button("Afsluiten", "danger", app.close)

        app.robot_state_changed.connect(self.on_robot_state)
        self.on_robot_state(app.robot_state, app.robot_message)

    def add_footer_button(self, text, kind, slot):
        btn = make_button(text, kind, slot)
        self.footer.insertWidget(self.footer.count() - 1, btn)
        return btn

    def on_robot_state(self, state, message):
        self.hint.setText("" if state == "connected" else
                          f"Niet verbonden ({self.app.robot.mode_label}): de partij wordt alleen op het scherm gespeeld.")


class BoardCheckScreen(Screen):
    crumb = "Bordpositie checken"

    def __init__(self, app):
        super().__init__(app)
        self.step_idx = 0
        self.active = False
        self._what = ""
        self._leave = False
        self.bg = Background()
        self.bg.done.connect(self._done)

        root = QVBoxLayout(self)
        root.setContentsMargins(56, 40, 56, 32)
        root.setSpacing(18)

        top = QHBoxLayout()
        self.back = make_button("← Terug", "secondary", self.go_back)
        top.addWidget(self.back)
        top.addStretch()
        root.addLayout(top)

        t = QLabel("Bordpositie checken")
        t.setObjectName("title")
        s = QLabel("De gesloten G2-gripper beweegt langs de 4 zijden van het dambord op de ingestelde checkhoogte zodat je het bord recht kunt leggen.")
        s.setObjectName("subtitle")
        s.setWordWrap(True)
        root.addWidget(t)
        root.addWidget(s)

        panel = QFrame()
        panel.setObjectName("panel")
        self.panel = panel
        pl = QVBoxLayout(panel)
        pl.setContentsMargins(26, 24, 26, 24)
        pl.setSpacing(16)

        self.status_lbl = QLabel("")
        self.status_lbl.setObjectName("h2")
        self.status_lbl.setWordWrap(True)
        pl.addWidget(self.status_lbl)

        self.coord_lbl = QLabel("")
        self.coord_lbl.setProperty("muted", True)
        pl.addWidget(self.coord_lbl)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(12)
        self.start_btn = make_button("Start controle (zijde 1/4)", "primary", self.start_check, 42)
        self.next_btn = make_button("Volgende zijde →", "primary", self.next_side, 42)
        self.stop_btn = make_button("Stoppen & grijper openen", "danger", self.finish_check, 42)
        btn_row.addWidget(self.start_btn)
        btn_row.addWidget(self.next_btn)
        btn_row.addWidget(self.stop_btn)
        btn_row.addStretch()
        pl.addLayout(btn_row)

        root.addWidget(panel)
        root.addStretch(1)

    def on_enter(self, **_):
        self.step_idx = 0
        self.active = False
        self._leave = False
        self.next_btn.setEnabled(False)
        self.stop_btn.setEnabled(False)
        if self.app.robot.connected:
            self.start_btn.setEnabled(True)
            self.status_lbl.setText(f"Klaar om de 4 zijden te controleren ({self.app.robot.mode_label}).")
            self.coord_lbl.setText("Druk op 'Start controle' om de grijper te sluiten en naar de voorzijde te bewegen.")
        else:
            self.start_btn.setEnabled(False)
            self.status_lbl.setText(f"Niet verbonden ({self.app.robot.mode_label}).")
            self.coord_lbl.setText("Verbind eerst via de knop rechtsboven.")

    def _call(self, what, fn, *args):
        self._what = what
        self.panel.setEnabled(False)
        self.back.setEnabled(False)
        self.bg.run(fn, *args)

    def start_check(self):
        self.step_idx = 0
        self.status_lbl.setText("Arm beweegt naar zijde 1...")
        self._call("step", self.app.robot.board_check_step, self.step_idx)

    def next_side(self):
        self.step_idx = (self.step_idx + 1) % 4
        self.status_lbl.setText(f"Arm beweegt naar zijde {self.step_idx + 1}...")
        self._call("step", self.app.robot.board_check_step, self.step_idx)

    def finish_check(self):
        self.status_lbl.setText("Arm keert terug en opent grijper...")
        self._call("finish", self.app.robot.board_check_finish)

    def go_back(self):
        if self.active:
            self._leave = True
            self.finish_check()
        else:
            self.app.show_screen("start")

    def _done(self, result, err):
        self.panel.setEnabled(True)
        self.back.setEnabled(True)
        if err:
            self.status_lbl.setText(f"Fout: {err}")
            self.coord_lbl.setText("")
            self.active = False
            self.next_btn.setEnabled(False)
            self.stop_btn.setEnabled(False)
            self.start_btn.setEnabled(self.app.robot.connected)
        elif self._what == "step":
            self.active = True
            self.start_btn.setEnabled(False)
            self.next_btn.setEnabled(True)
            self.stop_btn.setEnabled(True)
            idx = result["index"] + 1
            total = result["total"]
            self.status_lbl.setText(f"[{idx}/{total}] {result['name']}")
            self.coord_lbl.setText(
                f"Positie: x = {result['x']:.1f} mm, y = {result['y']:.1f} mm, z = {result['z']:.1f} mm.\n"
                "Leg het bord recht langs de grijper en klik op 'Volgende zijde' of 'Stoppen'."
            )
        elif self._what == "finish":
            self.active = False
            self.start_btn.setEnabled(self.app.robot.connected)
            self.next_btn.setEnabled(False)
            self.stop_btn.setEnabled(False)
            self.status_lbl.setText("Controle afgerond. Grijper is weer geopend.")
            self.coord_lbl.setText("")

        if self._leave and not self.active:
            self._leave = False
            self.app.show_screen("start")


class DifficultyScreen(Screen):
    crumb = "Moeilijkheid"

    def __init__(self, app):
        super().__init__(app)
        right = two_column(self)
        right.addWidget(make_button("← Terug", "secondary", lambda: app.show_screen("start")),
                        alignment=Qt.AlignLeft)
        right.addSpacing(14)
        self.title = QLabel("Moeilijkheid")
        self.title.setObjectName("title")
        self.sub = QLabel("")
        self.sub.setObjectName("subtitle")
        right.addWidget(self.title)
        right.addWidget(self.sub)
        right.addSpacing(18)
        self.rows = QVBoxLayout()
        self.rows.setSpacing(10)
        right.addLayout(self.rows)
        right.addStretch(1)

    def on_enter(self, mode=None, **_):
        self.sub.setText(mode.title)
        clear_layout(self.rows)
        total = len(DIFFICULTIES)
        for i, d in enumerate(DIFFICULTIES, 1):
            dots = "●" * i + "○" * (total - i)
            self.rows.addWidget(RowButton(f"{i:02d}", d.label, d.description, dots,
                                          lambda _=False, d=d: self.app.start_game(mode, d)))


class GameScreen(Screen):
    crumb = "Partij"

    def __init__(self, app):
        super().__init__(app)
        self.session = None
        self.mode = self.difficulty = None
        self.selected = None
        self.targets = []
        self.lines = []
        self._after_stop = None

        root = QHBoxLayout(self)
        root.setContentsMargins(28, 24, 28, 24)
        root.setSpacing(24)

        self.board = BoardWidget()
        self.board.to_rc = ros_to_game_rc
        self.board.square_clicked.connect(self.on_square)
        root.addWidget(self.board, 1)

        side = QFrame()
        side.setObjectName("panel")
        side.setFixedWidth(340)
        sl = QVBoxLayout(side)
        sl.setContentsMargins(22, 20, 22, 20)
        sl.setSpacing(10)

        def section(text):
            lbl = QLabel(text.upper())
            lbl.setObjectName("section")
            return lbl

        sl.addWidget(section("Partij"))
        self.mode_lbl = QLabel("")
        self.mode_lbl.setObjectName("h2")
        self.diff_lbl = QLabel("")
        self.diff_lbl.setProperty("muted", True)
        sl.addWidget(self.mode_lbl)
        sl.addWidget(self.diff_lbl)
        sl.addSpacing(4)
        sl.addWidget(hline())

        self.turn_lbl = QLabel("")
        self.turn_lbl.setObjectName("turn")
        self.turn_lbl.setWordWrap(True)
        self.turn_sub = QLabel("")
        self.turn_sub.setProperty("muted", True)
        self.turn_sub.setWordWrap(True)
        sl.addWidget(self.turn_lbl)
        sl.addWidget(self.turn_sub)
        sl.addSpacing(4)
        sl.addWidget(hline())

        sl.addWidget(section("Stand"))
        # Speler 1 (-1) is altijd wit; Speler 2 (1) is altijd zwart
        self.rows = {-1: PlayerRow(False), 1: PlayerRow(True)}
        sl.addWidget(self.rows[-1])
        sl.addWidget(self.rows[1])
        sl.addSpacing(4)
        sl.addWidget(hline())

        sl.addWidget(section("Verloop"))
        self.log_lbl = QLabel("")
        self.log_lbl.setProperty("muted", True)
        self.log_lbl.setWordWrap(True)
        self.log_lbl.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        sl.addWidget(self.log_lbl, 1)

        self.side_buttons = QVBoxLayout()
        self.side_buttons.setSpacing(8)
        sl.addLayout(self.side_buttons)
        self.add_side_button("Nieuwe partij", "secondary", self.new_game)
        self.back_btn = self.add_side_button("Stoppen", "danger", self.go_back)
        root.addWidget(side)

    def add_side_button(self, text, kind, slot):
        b = make_button(text, kind, slot, 40)
        self.side_buttons.addWidget(b)
        return b

    def on_enter(self, mode=None, difficulty=None, **_):
        self.mode, self.difficulty = mode, difficulty
        self.crumb = f"Partij · {mode.title}"
        self.mode_lbl.setText(mode.title)
        self.diff_lbl.setText(f"Moeilijkheid: {difficulty.label}" if difficulty else "Geen AI-niveau")
        self._start_session()

    def _start_session(self):
        self.selected, self.targets, self.lines = None, [], []
        self.back_btn.setEnabled(True)
        s = self.session = GameSession(self.mode, self.difficulty, self.app.robot)
        s.board_changed.connect(self.refresh)
        s.busy_changed.connect(self.refresh)
        s.game_over.connect(self.refresh)
        s.status.connect(self.on_status)
        s.stopped.connect(self.on_stopped)
        s.start()
        self.refresh()

    def stop_session(self, then):
        self._after_stop = then
        self.back_btn.setEnabled(False)
        if self.session.busy:
            self.on_status("Stoppen na de huidige beweging...")
        self.session.request_stop()

    def on_stopped(self):
        cb, self._after_stop = self._after_stop, None
        if cb:
            cb()

    def go_back(self):
        self.stop_session(lambda: self.app.show_screen("start"))

    def new_game(self):
        self.stop_session(self._start_session)

    def on_square(self, col, row):
        s = self.session
        if not s or not s.is_human_turn():
            return
        owner = s.side_at(col, row)
        if owner == s.turn and (col, row) != self.selected:
            self.selected = (col, row)
            self.targets = s.legal_destinations(col, row)
            if not self.targets:
                self.on_status("Dit stuk kan nu niet zetten (slaan is verplicht).")
        elif self.selected is not None and (col, row) in self.targets:
            frm, self.selected, self.targets = self.selected, None, []
            s.try_move(frm, (col, row))
        else:
            self.selected, self.targets = None, []
        self.refresh()

    def on_status(self, text):
        self.lines = (self.lines + [text])[-8:]
        self.log_lbl.setText("\n".join(self.lines))

    def refresh(self, *_):
        s = self.session
        if not s:
            return
        self.board.set_state(s.snapshot, self.selected, self.targets, s.last_move, s.is_human_turn())
        if s.over:
            self.turn_lbl.setText("Gelijkspel" if s.winner == 0 else f"{s.side_label(s.winner)} wint")
            self.turn_sub.setText("Start een nieuwe partij of stop.")
        else:
            self.turn_lbl.setText(f"{s.side_label(s.turn)} aan zet")
            self.turn_sub.setText("Arm is bezig..." if s.busy else
                                  "Klik een stuk en dan een doelvak." if s.is_human_turn() else "")
        a, b = s.counts()
        n0, n1 = s.mode.names
        self.rows[-1].update_row(n0, f"{b} stukken · {s.captured[-1]} geslagen", not s.over and s.turn == -1)
        self.rows[1].update_row(n1, f"{a} stukken · {s.captured[1]} geslagen", not s.over and s.turn == 1)


class CalibrationScreen(Screen):
    crumb = "Kalibratie"
    STEPS = (-5, -1, 1, 5)

    def __init__(self, app):
        super().__init__(app)
        self.active = False
        self._what = ""
        self._leave = False
        self.bg = Background()
        self.bg.done.connect(self._done)

        root = QVBoxLayout(self)
        root.setContentsMargins(56, 40, 56, 32)
        root.setSpacing(18)
        top = QHBoxLayout()
        self.back = make_button("← Terug", "secondary", self.go_back)
        top.addWidget(self.back)
        top.addStretch()
        root.addLayout(top)
        t = QLabel("Kalibratie")
        t.setObjectName("title")
        s = QLabel("Zet de grijper boven een vak en stuur bij tot hij precies in het midden staat.")
        s.setObjectName("subtitle")
        root.addWidget(t)
        root.addWidget(s)

        panel = QFrame()
        panel.setObjectName("panel")
        self.panel = panel
        pl = QVBoxLayout(panel)
        pl.setContentsMargins(26, 24, 26, 24)
        pl.setSpacing(16)

        row = QHBoxLayout()
        self.file = QComboBox()
        self.file.addItems(list(FILES))
        self.rank = QComboBox()
        self.rank.addItems([str(i) for i in range(1, N + 1)])
        row.addWidget(QLabel("Vak:"))
        row.addWidget(self.file)
        row.addWidget(self.rank)
        row.addWidget(make_button("Ga naar vak", "primary", self.goto))
        row.addStretch()
        pl.addLayout(row)

        self.nudge_box = QWidget()
        grid = QGridLayout(self.nudge_box)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(10)
        for r, (label, axis) in enumerate((("X (weg van robot)", 0), ("Y (richting kolom a)", 1))):
            grid.addWidget(QLabel(label), r, 0)
            for c, step in enumerate(self.STEPS, 1):
                dx, dy = (step, 0) if axis == 0 else (0, step)
                grid.addWidget(make_button(f"{step:+d} mm", "secondary",
                                           lambda _=False, dx=dx, dy=dy: self.nudge(dx, dy), 38), r, c)
        grid.setColumnStretch(0, 1)
        pl.addWidget(self.nudge_box)
        self.nudge_box.setEnabled(False)

        self.result = QLabel("Verbind eerst met de robot en kies een vak.")
        self.result.setWordWrap(True)
        self.result.setTextInteractionFlags(Qt.TextSelectableByMouse)
        pl.addWidget(self.result)
        self.finish_btn = make_button("Klaar (arm omhoog)", "primary", self.finish, 42)
        self.finish_btn.setEnabled(False)
        pl.addWidget(self.finish_btn)
        root.addWidget(panel)
        root.addStretch(1)

    def on_enter(self, **_):
        self.active = False
        self.nudge_box.setEnabled(False)
        self.finish_btn.setEnabled(False)
        self.result.setText("Verbind eerst met de robot en kies een vak."
                            if not self.app.robot.connected else "Kies een vak en druk op 'Ga naar vak'.")

    def _call(self, what, fn, *args):
        self._what = what
        self.panel.setEnabled(False)
        self.back.setEnabled(False)
        self.bg.run(fn, *args)

    def goto(self):
        if not self.app.robot.connected:
            self.result.setText("Niet verbonden met de robot.")
            return
        self._call("goto", self.app.robot.calibrate_goto, self.file.currentIndex(), self.rank.currentIndex())

    def nudge(self, dx, dy):
        self._call("nudge", self.app.robot.calibrate_nudge, dx, dy)

    def finish(self):
        self._call("finish", self.app.robot.calibrate_finish)

    def go_back(self):
        if self.active:
            self._leave = True
            self.finish()
        else:
            self.app.show_screen("start")

    def _done(self, result, err):
        self.panel.setEnabled(True)
        self.back.setEnabled(True)
        sq = f"{self.file.currentText()}{self.rank.currentText()}"
        if err:
            self.result.setText(f"Fout: {err}")
            self.active = False
        elif self._what in ("goto", "nudge"):
            self.active = True
            self.nudge_box.setEnabled(True)
            self.finish_btn.setEnabled(True)
            self.result.setText(f"{sq}: huidige correctie dx = {result[0]:.1f} mm, dy = {result[1]:.1f} mm")
        elif self._what == "finish":
            self.active = False
            self.nudge_box.setEnabled(False)
            self.finish_btn.setEnabled(False)
            self.result.setText(f"Gemeten afwijking voor {sq}: dx = {result[0]:.1f} mm, dy = {result[1]:.1f} mm.\n"
                                f"Zet dit in test_gui.py bij GLOBAL_OFFSET_* of CORNER_OFFSETS_MM.")
        if self._leave and not self.active:
            self._leave = False
            self.app.show_screen("start")


SCREENS = {
    "start": StartScreen,
    "board_check": BoardCheckScreen,
    "difficulty": DifficultyScreen,
    "game": GameScreen,
    "calibration": CalibrationScreen,
}


# =============================== Hoofdvenster ===============================
class MainWindow(QMainWindow):
    robot_state_changed = Signal(str, str)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Dammen")
        self.resize(1320, 820)
        self.setMinimumSize(1100, 720)

        self.robot = RobotController(simulation_mode=False)
        self.robot_state, self.robot_message = "disconnected", "Niet verbonden"
        self._bg = Background()
        self._bg.done.connect(self._on_connect_done)

        central = QWidget()
        v = QVBoxLayout(central)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)
        v.addWidget(self._build_header())
        self.stack = QStackedWidget()
        v.addWidget(self.stack, 1)
        v.addWidget(self._build_footer())
        self.setCentralWidget(central)

        self.screens = {}
        for name, cls in SCREENS.items():
            self.screens[name] = cls(self)
            self.stack.addWidget(self.screens[name])
        self._refresh_header()
        self.show_screen("start")
        if AUTO_CONNECT:
            QTimer.singleShot(300, self.connect_robot)

    def _build_header(self):
        h = QFrame()
        h.setObjectName("header")
        h.setFixedHeight(62)
        lay = QHBoxLayout(h)
        lay.setContentsMargins(28, 0, 28, 0)
        lay.setSpacing(16)
        brand = QLabel("D\u2009A\u2009M\u2009M\u2009E\u2009N")
        brand.setObjectName("brand")
        sep = QFrame()
        sep.setObjectName("vsep")
        sep.setFixedSize(1, 24)
        self.crumb = QLabel("")
        self.crumb.setObjectName("crumb")
        self.status = StatusLine()
        self.mode_btn = make_button("robotarm", "ghost", self.toggle_mode, 30)
        self.connect_btn = make_button("verbinden", "ghost", self.toggle_robot, 30)
        lay.addWidget(brand)
        lay.addWidget(sep)
        lay.addWidget(self.crumb)
        lay.addStretch()
        lay.addWidget(self.status)
        lay.addWidget(self.mode_btn)
        lay.addWidget(self.connect_btn)
        return h

    def _build_footer(self):
        f = QFrame()
        f.setObjectName("footerBar")
        f.setFixedHeight(32)
        lay = QHBoxLayout(f)
        lay.setContentsMargins(28, 0, 28, 0)
        lay.setSpacing(12)

        authors_lbl = QLabel(f"Auteurs: {AUTEURS}")
        authors_lbl.setObjectName("footerNote")

        copy_lbl = QLabel(f"© {COPYRIGHT_JAAR} {COPYRIGHT_HOUDER} — {LICENSE_INFO}")
        copy_lbl.setObjectName("footerNote")

        lay.addWidget(authors_lbl)
        lay.addStretch()
        lay.addWidget(copy_lbl)
        return f

    def _refresh_header(self):
        is_sim = bool(self.robot.simulation_mode)
        self.mode_btn.setText("simulatie" if is_sim else "robotarm")
        label = self.robot.mode_label.capitalize()
        self.status.set_state(self.robot_state, f"{label} · {self.robot_message}")
        self.connect_btn.setEnabled(self.robot_state != "connecting")
        self.mode_btn.setEnabled(self.robot_state != "connecting")
        self.connect_btn.setText("verbreken" if self.robot_state == "connected" else
                                 "opnieuw proberen" if self.robot_state == "error" else "verbinden")

    def toggle_mode(self):
        if self.robot_state == "connecting":
            return
        self.robot.disconnect()
        self.robot.set_simulation_mode(not self.robot.simulation_mode)
        self._set_robot_state("connecting", f"Verbinden ({self.robot.mode_label})...")
        self._bg.run(self.robot.connect)

    def show_screen(self, name, **kwargs):
        screen = self.screens[name]
        screen.on_enter(**kwargs)
        self.crumb.setText(screen.crumb)
        self.stack.setCurrentWidget(screen)

    def choose_mode(self, mode):
        if mode.needs_difficulty:
            self.show_screen("difficulty", mode=mode)
        else:
            self.start_game(mode, None)

    def start_game(self, mode, difficulty):
        self.show_screen("game", mode=mode, difficulty=difficulty)

    def _set_robot_state(self, state, msg):
        self.robot_state, self.robot_message = state, msg
        self._refresh_header()
        self.robot_state_changed.emit(state, msg)

    def toggle_robot(self):
        if self.robot_state == "connected":
            self.robot.disconnect()
            self._set_robot_state("disconnected", "Niet verbonden")
        else:
            self.connect_robot()

    def connect_robot(self):
        if self.robot_state == "connecting":
            return
        self._set_robot_state("connecting", f"Verbinden ({self.robot.mode_label})...")
        self._bg.run(self.robot.connect)

    def _on_connect_done(self, _res, err):
        if err:
            self._set_robot_state("error", f"Niet verbonden: {err}")
        else:
            self._set_robot_state("connected", f"Verbonden ({self.robot.mode_label})")

    def closeEvent(self, event):
        game = self.screens["game"]
        if game.session:
            game.session.request_stop()
        self.robot.disconnect()
        super().closeEvent(event)
