"""Widget dùng trong lidar_gui_qt.ui (promoted widgets của Qt Designer).

Các lớp ở đây giữ cách gọi giống widget tkinter cũ (config / get / insert / curselection ...)
để phần logic của lidar_gui_qt.py chạy nguyên vẹn. Màu sắc và cỡ chữ nằm trong file .ui
(thuộc tính động như neon / tone / neonBorder và styleSheet của form), sửa bằng Qt Designer.
"""
import os
import random

# Giao diện Qt: ưu tiên PySide6, nếu không có thì dùng PyQt5 (sudo apt install python3-pyqt5)
try:
    from PySide6.QtCore import Qt, QTimer, QRectF, QFile, QObject
    from PySide6.QtGui import QColor, QFont, QFontDatabase, QImage, QPainter, QPalette, QPen, QPixmap
    from PySide6.QtWidgets import (
        QApplication, QAbstractItemView, QButtonGroup, QCheckBox, QFrame, QInputDialog, QLabel,
        QLineEdit, QListWidget, QMainWindow, QMessageBox, QPushButton, QSizePolicy, QTableWidgetItem,
        QWidget)
    QT_API = "PySide6"
except ImportError:
    from PyQt5.QtCore import Qt, QTimer, QRectF, QFile, QObject
    from PyQt5.QtGui import QColor, QFont, QFontDatabase, QImage, QPainter, QPalette, QPen, QPixmap
    from PyQt5.QtWidgets import (
        QApplication, QAbstractItemView, QButtonGroup, QCheckBox, QFrame, QInputDialog, QLabel,
        QLineEdit, QListWidget, QMainWindow, QMessageBox, QPushButton, QSizePolicy, QTableWidgetItem,
        QWidget)
    QT_API = "PyQt5"

# Bảng màu (giống lidar_gui_qt.py) — dùng cho phần tự vẽ: banner, thanh tiến trình
BG_DEEP = "#070913"
BG_PANEL = "#0f1428"
BG_CARD = "#161d38"
NEON_CYAN = "#00f3ff"
NEON_PINK = "#ff00a0"
NEON_PURPLE = "#9d00ff"
NEON_GREEN = "#00ff9d"
NEON_YELLOW = "#ffe600"
NEON_RED = "#ff2a6d"
TEXT_MAIN = "#e2f1ff"
TEXT_MUTED = "#6c809a"
BTN_DARK = "#2b3868"

END, NORMAL, DISABLED = "end", "normal", "disabled"
MONO = "Consolas"


def init_fonts(app):
    """Chọn font đơn cách có sẵn (Ubuntu thường không có Consolas) làm font mặc định của app."""
    global MONO
    try:
        fams = set(QFontDatabase.families())
    except TypeError:
        fams = set(QFontDatabase().families())
    for f in ("Consolas", "DejaVu Sans Mono", "Liberation Mono", "Noto Sans Mono", "Monospace"):
        if f in fams:
            MONO = f
            break
    app.setFont(QFont(MONO, 9))


def qfont(size=9, bold=False):
    f = QFont(MONO, size)
    f.setBold(bold)
    return f


# ---------------------------------------------------------------- hộp thoại (thay tkinter)
def _dialog_parent():
    return QApplication.activeWindow()


class _QtMessageBox:
    """Thay tkinter.messagebox: cùng tên hàm, cùng tham số."""

    @staticmethod
    def showwarning(title, message, **_):
        QMessageBox.warning(_dialog_parent(), title, message)

    @staticmethod
    def showerror(title, message, **_):
        QMessageBox.critical(_dialog_parent(), title, message)

    @staticmethod
    def showinfo(title, message, **_):
        QMessageBox.information(_dialog_parent(), title, message)

    @staticmethod
    def askyesno(title, message, **_):
        ans = QMessageBox.question(_dialog_parent(), title, message,
                                   QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        return ans == QMessageBox.Yes


class _QtSimpleDialog:
    """Thay tkinter.simpledialog.askstring."""

    @staticmethod
    def askstring(title, prompt, parent=None, initialvalue=None, **_):
        par = parent if isinstance(parent, QWidget) else _dialog_parent()
        text, ok = QInputDialog.getText(par, title, prompt, QLineEdit.Normal, initialvalue or "")
        return text if ok else None


messagebox = _QtMessageBox()
simpledialog = _QtSimpleDialog()


# ---------------------------------------------------------------- widget có API kiểu Tk
class NLabel(QLabel):
    """QLabel có config(text=, fg=, bg=, image="") giống tk.Label.
    fg/bg đổi lúc chạy được ghi vào styleSheet riêng, đè lên màu đặt trong file .ui."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setTextFormat(Qt.PlainText)
        self._fg = self._bg = None

    def config(self, text=None, fg=None, bg=None, image=None, **_):
        if isinstance(image, str) and image == "":
            self.clear()
        if text is not None and text != self.text():
            self.setText(text)
        changed = False
        if fg is not None and fg != self._fg:
            self._fg, changed = fg, True
        if bg is not None and bg != self._bg:
            self._bg, changed = bg, True
        if changed:
            css = (f"color: {self._fg};" if self._fg else "") + (f" background: {self._bg};" if self._bg else "")
            self.setStyleSheet(f"QLabel {{ {css} }}")

    configure = config

    def winfo_width(self):
        return self.width()

    def winfo_height(self):
        return self.height()


class PreviewLabel(NLabel):
    """Màn hình hiển thị đồ thị PNG: không tự giãn theo ảnh, báo khi đổi kích thước để vẽ lại."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setMinimumSize(1, 1)
        self.on_resize = None

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self.on_resize:
            self.on_resize()


class NEntry(QLineEdit):
    """QLineEdit có get()/delete()/insert() giống tk.Entry."""

    def get(self):
        return self.text()

    def delete(self, first, last=None):
        s = self.text()
        i = len(s) if first == END else int(first)
        j = len(s) if last == END else (i + 1 if last is None else int(last))
        self.setText(s[:i] + s[j:])

    def insert(self, index, value):
        s = self.text()
        i = len(s) if index == END else int(index)
        self.setText(s[:i] + str(value) + s[i:])


class NButton(QPushButton):
    """config(state=NORMAL/DISABLED) giống tk.Button."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setCursor(Qt.PointingHandCursor)

    def config(self, state=None, **_):
        if state is not None:
            self.setEnabled(state != DISABLED)

    configure = config


class NCheck(QCheckBox):
    """QCheckBox gộp luôn BooleanVar: get()/set() và config(state=)."""

    def get(self):
        return self.isChecked()

    def set(self, value):
        self.setChecked(bool(value))

    def config(self, state=None, **_):
        if state is not None:
            self.setEnabled(state != DISABLED)

    configure = config


class NListbox(QListWidget):
    """QListWidget có curselection()/get()/delete()/insert() giống tk.Listbox."""

    def curselection(self):
        return tuple(sorted(self.row(it) for it in self.selectedItems()))

    def get(self, index):
        return self.item(int(index)).text()

    def delete(self, first, last=None):
        # Xoá danh sách không phát tín hiệu chọn (giống tk: delete không sinh <<ListboxSelect>>)
        self.blockSignals(True)
        if first == 0 and last == END:
            self.clear()
        else:
            i = int(first)
            j = self.count() - 1 if last == END else (i if last is None else int(last))
            for r in range(j, i - 1, -1):
                self.takeItem(r)
        self.blockSignals(False)

    def insert(self, index, value):
        if index == END:
            self.addItem(str(value))
        else:
            self.insertItem(int(index), str(value))


class RadioVar:
    """Thay tk.IntVar cho nhóm radio: get()/set() theo id của nút."""

    def __init__(self, parent=None):
        self.group = QButtonGroup(parent)
        self.group.setExclusive(True)

    def add(self, button, value):
        self.group.addButton(button, int(value))

    def get(self):
        return self.group.checkedId()

    def set(self, value):
        b = self.group.button(int(value))
        if b is not None:
            b.setChecked(True)


def set_neon_border(frame, color_name):
    """Đổi màu viền khung (thuộc tính neonBorder trong .ui) rồi áp lại style cho riêng khung đó."""
    if frame.property("neonBorder") != color_name:
        frame.setProperty("neonBorder", color_name)
        frame.style().unpolish(frame)
        frame.style().polish(frame)
        frame.update()


# ---------------------------------------------------------------- phần tự vẽ
class _Painter:
    """Bọc QPainter với các lệnh vẽ kiểu tk.Canvas (toạ độ x1, y1, x2, y2)."""

    def __init__(self, widget):
        self.p = QPainter(widget)

    def _pen(self, color, width=1, dash=None):
        if not color:
            return QPen(Qt.NoPen)
        pen = QPen(QColor(color))
        pen.setWidthF(width)
        if dash:
            pen.setDashPattern([float(d) for d in dash])
        return pen

    def line(self, x1, y1, x2, y2, fill, width=1, dash=None):
        self.p.setRenderHint(QPainter.Antialiasing, False)
        self.p.setPen(self._pen(fill, width, dash))
        self.p.drawLine(int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2)))

    def rect(self, x1, y1, x2, y2, fill="", outline="", width=1):
        self.p.setRenderHint(QPainter.Antialiasing, False)
        self.p.setPen(self._pen(outline, width))
        self.p.setBrush(QColor(fill) if fill else Qt.NoBrush)
        self.p.drawRect(QRectF(x1, y1, x2 - x1, y2 - y1))

    def oval(self, x1, y1, x2, y2, fill="", outline=""):
        self.p.setRenderHint(QPainter.Antialiasing, True)
        self.p.setPen(self._pen(outline))
        self.p.setBrush(QColor(fill) if fill else Qt.NoBrush)
        self.p.drawEllipse(QRectF(x1, y1, x2 - x1, y2 - y1))

    def text(self, cx, cy, text, font, fill):
        self.p.setRenderHint(QPainter.Antialiasing, True)
        self.p.setFont(font)
        self.p.setPen(QColor(fill))
        self.p.drawText(QRectF(cx - 2000, cy - 20, 4000, 40), Qt.AlignCenter, text)

    def end(self):
        self.p.end()


class CyberBanner(QWidget):
    """Banner thành phố neon phía trên cửa sổ."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(64)

    def paintEvent(self, e):
        c = _Painter(self)
        w = self.width()
        if w < 300:
            w = 1400
        h = 64
        c.p.fillRect(self.rect(), QColor("#050711"))

        rng = random.Random(42)
        for _ in range(55):
            sx = rng.randint(10, w - 10)
            sy = rng.randint(4, 34)
            color = rng.choice(["#ffffff", NEON_CYAN, NEON_PINK])
            c.oval(sx, sy, sx + 2, sy + 2, fill=color)

        left_buildings = [
            (4, 24, 42, NEON_CYAN), (48, 10, 38, NEON_PINK), (88, 28, 48, NEON_PURPLE),
            (138, 8, 36, NEON_CYAN), (176, 20, 42, NEON_PINK), (220, 16, 36, NEON_GREEN),
        ]
        right_buildings = [
            (w - 256, 18, 36, NEON_PURPLE), (w - 218, 10, 40, NEON_CYAN),
            (w - 176, 24, 44, NEON_PINK), (w - 130, 8, 38, NEON_CYAN),
            (w - 90, 18, 42, NEON_PURPLE), (w - 46, 12, 42, NEON_PINK),
        ]
        for bx, by, bw, neon in (left_buildings + right_buildings):
            c.rect(bx, by, bx + bw, h, fill="#0c1124", outline=neon, width=1)
            for wy in range(by + 6, h - 6, 7):
                c.line(bx + 5, wy, bx + bw - 5, wy, fill=neon, dash=(2, 4))

        c.line(0, 52, w, 52, fill=NEON_PINK, width=2)
        c.line(0, 61, w, 61, fill=NEON_CYAN, width=2)

        center_x = w / 2
        c.text(center_x, 20, "⚡ NIGHT CITY LIDAR X4 // ME4511 SIGNAL PROCESSING CENTER ⚡",
               qfont(14, True), NEON_CYAN)
        c.text(center_x, 40, "[ ROS 2 HUMBLE ]   •   [ 5-STEP SCIENTIFIC WORKFLOW ]   •   [ CYBER-LED UI ]",
               qfont(9, True), NEON_PINK)
        c.end()


class ProgressRobot(QWidget):
    """Thanh tiến trình + robot chạy (giống canvas tiến trình bản Tk)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(62)
        self.setMinimumWidth(200)
        self.percent = 0.0
        self.running = False
        self.frame = 0

    def set_progress(self, percent, running, frame):
        self.percent, self.running, self.frame = percent, running, frame
        self.update()

    def paintEvent(self, e):
        c = _Painter(self)
        w, h = self.width(), self.height()
        c.p.fillRect(self.rect(), QColor(BG_DEEP))
        bar_x1, bar_x2 = 20, w - 24
        bar_y1, bar_y2 = 40, 52
        bar_width = bar_x2 - bar_x1

        for gx in range(0, w, 25):
            c.line(gx, 0, gx, h, fill="#11172e")
        c.rect(0, 0, w - 1, h - 1, outline=BTN_DARK)

        c.rect(bar_x1, bar_y1, bar_x2, bar_y2, fill="#0b1021", outline=NEON_PURPLE, width=1)

        pct = max(0.0, min(100.0, self.percent))
        fill_w = (pct / 100.0) * bar_width
        tip_x = bar_x1 + fill_w

        if fill_w > 1:
            c.rect(bar_x1, bar_y1 - 1, tip_x, bar_y2 + 1, outline=NEON_PINK, width=1)
            c.rect(bar_x1 + 1, bar_y1 + 1, tip_x, bar_y2 - 1, fill=NEON_CYAN)
            for sx in range(int(bar_x1 + 6), int(tip_x), 8):
                c.line(sx, bar_y1 + 1, sx - 3, bar_y2 - 1, fill=BG_DEEP, width=1)

        c.text(w / 2, bar_y1 + 6, f"{pct:.1f}%", qfont(9, True), "#ffffff" if pct < 52 else BG_DEEP)

        is_running = self.running
        frame = self.frame
        bounce = (frame % 2) * 2 if is_running else 0
        leg_swing = [6, 2, -6, -2][frame % 4] if is_running else 2

        rx = tip_x
        ry = bar_y1 - 4 - bounce

        if is_running and pct > 0:
            for i in range(3):
                px = rx - 10 - (frame * 3 + i * 6) % 18
                py = ry - 6 + (i * 4)
                p_color = NEON_PINK if (i + frame) % 2 == 0 else NEON_CYAN
                c.oval(px, py, px + 3, py + 3, fill=p_color)

        c.line(rx - 2, ry - 4, rx - 2 + leg_swing, bar_y1, fill=NEON_PINK, width=2)
        c.line(rx + 2, ry - 4, rx + 2 - leg_swing, bar_y1, fill=NEON_CYAN, width=2)
        c.rect(rx - 7, ry - 15, rx + 7, ry - 4, fill="#192549", outline=NEON_CYAN, width=1)
        core_color = NEON_GREEN if is_running else NEON_PURPLE
        c.oval(rx - 2, ry - 12, rx + 2, ry - 8, fill=core_color)
        c.line(rx, ry - 12, rx - leg_swing, ry - 6, fill=NEON_YELLOW, width=2)
        c.rect(rx - 6, ry - 24, rx + 6, ry - 15, fill="#192549", outline=NEON_PINK, width=1)
        visor_color = NEON_YELLOW if (frame % 2 == 0 and is_running) else NEON_CYAN
        c.rect(rx + 1, ry - 22, rx + 6, ry - 19, fill=visor_color)
        c.oval(rx - 3, ry - 28, rx + 3, ry - 24, fill=NEON_PURPLE, outline=NEON_CYAN)
        if is_running:
            beam_dir = 14 if (frame % 2 == 0) else -14
            c.line(rx, ry - 26, rx + beam_dir, ry - 32, fill=NEON_GREEN, width=1, dash=(2, 2))
        c.end()


CUSTOM_WIDGETS = (NLabel, PreviewLabel, NEntry, NButton, NCheck, NListbox, CyberBanner, ProgressRobot)


def load_ui(path):
    """Nạp file .ui (cả PySide6 lẫn PyQt5), trả về widget gốc của form."""
    if QT_API == "PySide6":
        from PySide6.QtUiTools import QUiLoader
        loader = QUiLoader()
        for cls in CUSTOM_WIDGETS:
            loader.registerCustomWidget(cls)
        f = QFile(path)
        if not f.open(QFile.ReadOnly):
            raise FileNotFoundError(path)
        try:
            form = loader.load(f)
        finally:
            f.close()
        if form is None:
            raise RuntimeError(f"Không nạp được {path}: {loader.errorString()}")
        return form
    from PyQt5 import uic
    return uic.loadUi(path)


def load_pixmap(path):
    """Đọc PNG thẳng từ file (không qua cache, vì PNG bị ghi đè cùng tên)."""
    img = QImage(path)
    return None if img.isNull() else QPixmap.fromImage(img)


UI_DIR = os.path.dirname(os.path.abspath(__file__))
