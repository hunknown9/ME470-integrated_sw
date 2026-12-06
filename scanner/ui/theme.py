"""Look of the desktop app: one dark theme (palette and style sheet), the bundled fonts
(Inter for the interface, JetBrains Mono for logs and readouts) and a few small widgets
shared by the windows (folder tabs over an island, flat collapsible sections, "i" info buttons,
overlays pinned to a corner of a 3D view).

Widgets opt into a style with dynamic properties: ``role`` on labels ("hint", "muted",
"mono"), ``variant`` on buttons ("primary", "success", "warning", "danger").
"""

from __future__ import annotations

from pathlib import Path

from PySide6 import QtCore, QtGui, QtWidgets

ASSETS = Path(__file__).parent / "assets"

# Black-and-grey dark theme (after Vercel's). The window is a black backdrop; the viewer
# and the side panel are rounded "islands" on it, each under a strip of folder tabs. Inside
# an island nothing has a frame of its own: controls are plain fills one step lighter,
# sections are separated by hairlines.
WINDOW_BG = "#000000"       # backdrop (and the title bar)
CARD_BG = "#0a0a0a"         # islands
VIEWER_BG = CARD_BG         # the 3D views blend into their island
INPUT_BG = "#1c1c1c"        # buttons, inputs
HOVER_BG = "#292929"
POPUP_BG = "#161616"        # dropdown lists, menus, info popups, tooltips
BORDER = "#222222"          # hairlines, island outline
BORDER_STRONG = "#2e2e2e"
TEXT = "#ededed"
TEXT_MUTED = "#a1a1a1"
TEXT_FAINT = "#707070"
DISABLED_BG = "#121212"
DISABLED_TEXT = "#555555"
ACCENT = "#0a7cff"          # ticks, sliders, focus
ACCENT_DIM = "#0d3566"      # ticked but disabled
ACCENT_WASH = "#1c1c1c"     # selected row
PRIMARY = "#ededed"         # the main action of a page: light button, dark text
PRIMARY_TEXT = "#0a0a0a"
GREEN = "#3ecf8e"
AMBER = "#f5a623"
RED = "#ff6166"
ISLAND_RADIUS = 14

UI_FAMILIES = ("Inter", "Segoe UI", "Helvetica Neue", "Arial")
MONO_FAMILIES = ("JetBrains Mono", "Cascadia Mono", "Consolas", "Menlo", "DejaVu Sans Mono")
UI_POINT_SIZE = 10
MONO_POINT_SIZE = 9

_fonts_loaded = False


def load_fonts() -> None:
    """Register the bundled fonts once (needs a running QGuiApplication)."""
    global _fonts_loaded
    if _fonts_loaded:
        return
    _fonts_loaded = True
    for path in sorted((ASSETS / "fonts").glob("*.ttf")):
        QtGui.QFontDatabase.addApplicationFont(str(path))


def ui_font(point_size: float = UI_POINT_SIZE) -> QtGui.QFont:
    load_fonts()
    font = QtGui.QFont()
    font.setFamilies(list(UI_FAMILIES))
    font.setPointSizeF(point_size)
    font.setHintingPreference(QtGui.QFont.HintingPreference.PreferNoHinting)
    return font


def mono_font(point_size: float = MONO_POINT_SIZE) -> QtGui.QFont:
    """Terminal-style font for logs and numeric readouts."""
    load_fonts()
    font = QtGui.QFont()
    font.setFamilies(list(MONO_FAMILIES))
    font.setStyleHint(QtGui.QFont.StyleHint.Monospace)
    font.setFixedPitch(True)
    font.setPointSizeF(point_size)
    return font


def set_role(widget: QtWidgets.QWidget, role: str) -> QtWidgets.QWidget:
    widget.setProperty("role", role)
    if role == "mono":
        widget.setFont(mono_font())
    return widget


def icon(name: str, colour: str = TEXT, disabled: str = DISABLED_TEXT) -> QtGui.QIcon:
    """``assets/icons/<name>.svg`` drawn in ``colour`` (and in ``disabled`` on a button that
    is switched off). The file must use ``currentColor``."""
    source = (ASSETS / "icons" / f"{name}.svg").read_text(encoding="utf-8")
    result = QtGui.QIcon()
    for mode, tint in ((QtGui.QIcon.Mode.Normal, colour), (QtGui.QIcon.Mode.Disabled, disabled)):
        pixmap = QtGui.QPixmap()
        big = source.replace("currentColor", tint).replace('width="16" height="16"',
                                                           'width="64" height="64"')
        pixmap.loadFromData(big.encode("utf-8"), "SVG")
        result.addPixmap(pixmap, mode)
    return result


def set_icon(button: QtWidgets.QAbstractButton, name: str, colour: str = TEXT) -> None:
    button.setIcon(icon(name, colour))
    button.setIconSize(QtCore.QSize(14, 14))


def set_variant(button: QtWidgets.QAbstractButton, variant: str) -> QtWidgets.QAbstractButton:
    button.setProperty("variant", variant)
    return button


def palette() -> QtGui.QPalette:
    roles = QtGui.QPalette.ColorRole
    colours = {
        roles.Window: WINDOW_BG, roles.WindowText: TEXT,
        roles.Base: INPUT_BG, roles.AlternateBase: CARD_BG,
        roles.Text: TEXT, roles.Button: INPUT_BG, roles.ButtonText: TEXT,
        roles.ToolTipBase: POPUP_BG, roles.ToolTipText: TEXT,
        roles.Highlight: ACCENT, roles.HighlightedText: "#ffffff",
        roles.PlaceholderText: TEXT_FAINT, roles.Link: ACCENT,
        roles.Light: BORDER_STRONG, roles.Midlight: BORDER, roles.Mid: BORDER,
        roles.Dark: "#050505", roles.Shadow: "#000000",
    }
    result = QtGui.QPalette()
    for role, colour in colours.items():
        result.setColor(role, QtGui.QColor(colour))
    disabled = QtGui.QPalette.ColorGroup.Disabled
    for role in (roles.WindowText, roles.Text, roles.ButtonText):
        result.setColor(disabled, role, QtGui.QColor(DISABLED_TEXT))
    return result


def style_sheet() -> str:
    icons = (ASSETS / "icons").as_posix()
    return STYLE_SHEET.replace("@icons", icons)


def _own_taskbar_entry() -> None:
    """Windows: show the app in the taskbar under its own icon, not Python's."""
    import sys

    if sys.platform == "win32":
        try:
            import ctypes

            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("me470.reconstruction")
        except Exception:
            pass


def apply_theme(app: QtWidgets.QApplication) -> None:
    app.setStyle("Fusion")
    app.setWindowIcon(QtGui.QIcon(str(ASSETS / "icons" / "app.png")))
    _own_taskbar_entry()
    app.setFont(ui_font())
    app.setPalette(palette())
    app.setStyleSheet(style_sheet())


STYLE_SHEET = f"""
QMainWindow, QDialog {{ background: {WINDOW_BG}; }}
QToolTip {{
    background: {POPUP_BG}; color: {TEXT}; border: 1px solid {BORDER_STRONG};
    border-radius: 6px; padding: 6px 8px;
}}

/* islands on the backdrop ---------------------------------------------------- */
QFrame#island {{
    background: {CARD_BG}; border: 1px solid {BORDER}; border-radius: {ISLAND_RADIUS}px;
}}
QFrame#island[flush="true"] {{ border-top-left-radius: 0px; }}
QFrame#island[flushRight="true"] {{ border-top-right-radius: 0px; }}
QSplitter::handle {{ background: transparent; }}
QTabWidget::pane {{ border: none; }}
QScrollArea {{ background: transparent; border: none; }}
QFrame#island QScrollArea > QWidget > QWidget {{ background: transparent; }}
QLabel#navMessage {{ color: {TEXT_FAINT}; background: transparent; }}
QLabel#chip {{ background: transparent; border: none; padding: 2px 2px; color: {TEXT}; }}
QLabel#banner {{
    background: #2a1214; color: #fecaca; border-radius: 10px; padding: 8px 14px;
    font-weight: 600;
}}

/* folder tabs over an island: the current one is part of the island ------------ */
QTabBar#tabStrip {{ background: transparent; }}
QTabBar#tabStrip::tab {{
    background: transparent; color: {TEXT_FAINT}; font-weight: 500;
    border: 1px solid transparent; border-bottom: none;
    border-top-left-radius: 10px; border-top-right-radius: 10px;
    padding: 8px 13px 9px 13px; margin: 0px 1px 0px 0px;
}}

/* menus ------------------------------------------------------------------------ */
QMenu {{
    background: {POPUP_BG}; color: {TEXT}; border: 1px solid {BORDER_STRONG};
    border-radius: 10px; padding: 4px;
}}
QMenu::item {{ padding: 6px 26px 6px 12px; border-radius: 6px; background: transparent; }}
QMenu::item:selected {{ background: {HOVER_BG}; }}
QMenu::item:disabled {{ color: {DISABLED_TEXT}; }}
QMenu::separator {{ height: 1px; background: {BORDER_STRONG}; margin: 4px 8px; }}

/* developer windows still use boxes ------------------------------------------ */
QGroupBox {{
    background: {CARD_BG}; border: 1px solid {BORDER}; border-radius: 10px;
    margin-top: 26px; padding: 8px 4px 4px 4px; font-weight: 600;
}}
QGroupBox::title {{
    subcontrol-origin: margin; subcontrol-position: top left; left: 4px; top: 4px;
    color: {TEXT_MUTED}; font-weight: 600;
}}
QGroupBox QLabel, QGroupBox QCheckBox, QGroupBox QRadioButton {{ font-weight: 400; }}
QFrame#inset {{ background: {WINDOW_BG}; border: none; border-radius: 8px; }}

QLabel[role="hint"] {{ color: {TEXT_MUTED}; }}
QLabel[role="muted"] {{ color: {TEXT_FAINT}; }}
QLabel[role="mono"] {{ color: #c6c6c6; }}

/* flat sections of the side pages (a title, the content, a hairline) ---------- */
QFrame#section {{ border: none; border-bottom: 1px solid {BORDER}; }}
QToolButton[role="section"] {{
    background: transparent; border: none; color: {TEXT}; font-weight: 600;
    padding: 10px 0px; text-align: left;
}}
QToolButton[role="section"]:hover {{ color: #ffffff; background: transparent; }}
QToolButton[role="section"]:pressed {{ background: transparent; }}
QToolButton#infoButton {{
    background: transparent; border: 1px solid {TEXT_FAINT}; border-radius: 9px; padding: 0;
    color: {TEXT_MUTED}; font-weight: 600; font-size: 11px; min-height: 0;
}}
QToolButton#infoButton:hover, QToolButton#infoButton:pressed {{
    background: {HOVER_BG}; border-color: {TEXT_MUTED}; color: {TEXT};
}}
QFrame#infoPopup {{
    background: {POPUP_BG}; border: 1px solid {BORDER_STRONG}; border-radius: 10px;
}}
QFrame#infoPopup QLabel {{ color: {TEXT}; background: transparent; }}

/* buttons: plain fills, no outline -------------------------------------------- */
QPushButton, QToolButton {{
    background: {INPUT_BG}; color: {TEXT}; border: none;
    border-radius: 8px; padding: 7px 12px; font-weight: 500; min-height: 18px;
}}
QToolButton {{ padding: 6px 8px; }}
QPushButton:hover, QToolButton:hover {{ background: {HOVER_BG}; }}
QPushButton:pressed, QToolButton:pressed {{ background: #161616; }}
QPushButton:disabled, QToolButton:disabled {{ background: {DISABLED_BG}; color: {DISABLED_TEXT}; }}
QPushButton[variant="primary"] {{ background: {PRIMARY}; color: {PRIMARY_TEXT}; font-weight: 600; }}
QPushButton[variant="primary"]:hover {{ background: #ffffff; }}
QPushButton[variant="primary"]:pressed {{ background: #c9c9c9; }}
QPushButton[variant="success"] {{ background: #1f9d63; color: white; font-weight: 600; }}
QPushButton[variant="success"]:hover {{ background: #25b271; }}
QPushButton[variant="success"]:pressed {{ background: #198151; }}
QPushButton[variant="warning"] {{ background: #2e2614; color: {AMBER}; }}
QPushButton[variant="warning"]:hover {{ background: #3a301a; }}
QPushButton[variant="primary"]:disabled, QPushButton[variant="success"]:disabled,
QPushButton[variant="warning"]:disabled {{ background: {DISABLED_BG}; color: {DISABLED_TEXT}; }}
QPushButton[variant="danger"] {{
    background: #f0323a; color: white; border-radius: 10px;
    font-weight: 700; font-size: 15px; letter-spacing: 1px;
}}
QPushButton[variant="danger"]:hover {{ background: #ff4d55; }}
QPushButton[variant="danger"]:pressed {{ background: #c9252c; }}
QPushButton[variant="danger"]:disabled {{ background: #4a181b; color: #c08a8d; }}
QLabel#keycap {{
    background: rgba(255, 255, 255, 46); color: white; border-radius: 5px;
    padding: 1px 7px; font-size: 11px; font-weight: 600;
}}

/* inputs ---------------------------------------------------------------------- */
QLineEdit, QAbstractSpinBox, QComboBox {{
    background: {INPUT_BG}; color: {TEXT}; border: 1px solid transparent;
    border-radius: 8px; padding: 4px 8px; min-height: 22px;
    selection-background-color: {ACCENT}; selection-color: white;
}}
QLineEdit:hover, QAbstractSpinBox:hover, QComboBox:hover {{ background: {HOVER_BG}; }}
QLineEdit:focus, QAbstractSpinBox:focus, QComboBox:focus {{ border-color: {ACCENT}; }}
QLineEdit:disabled, QAbstractSpinBox:disabled, QComboBox:disabled {{
    background: {DISABLED_BG}; color: {DISABLED_TEXT};
}}
QComboBox QLineEdit {{ background: transparent; border: none; padding: 0; min-height: 0; }}
QAbstractSpinBox {{ padding-right: 22px; }}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{
    subcontrol-origin: border; width: 20px; border: none; background: transparent;
}}
QAbstractSpinBox::up-button {{ subcontrol-position: top right; border-top-right-radius: 8px; }}
QAbstractSpinBox::down-button {{ subcontrol-position: bottom right; border-bottom-right-radius: 8px; }}
QAbstractSpinBox::up-arrow {{ image: url("@icons/chevron-up.svg"); width: 10px; height: 10px; }}
QAbstractSpinBox::down-arrow {{ image: url("@icons/chevron-down.svg"); width: 10px; height: 10px; }}
/* dropdown: a compact list that opens under its button, as wide as the button */
QComboBox {{ padding-right: 24px; combobox-popup: 0; }}
QComboBox::drop-down {{
    subcontrol-origin: padding; subcontrol-position: center right; width: 22px; border: none;
}}
QComboBox::down-arrow {{ image: url("@icons/chevron-down.svg"); width: 12px; height: 12px; }}
QComboBox QAbstractItemView {{
    background: {POPUP_BG}; color: {TEXT}; border: 1px solid {BORDER_STRONG};
    border-radius: 10px; padding: 4px; outline: 0;
}}
QComboBox QAbstractItemView::item {{
    padding: 5px 8px; border-radius: 6px; min-height: 20px; border: none;
}}
QComboBox QAbstractItemView::item:selected, QComboBox QAbstractItemView::item:hover {{
    background: {HOVER_BG}; color: {TEXT};
}}

QCheckBox, QRadioButton {{ spacing: 8px; color: {TEXT}; background: transparent; }}
QCheckBox:disabled, QRadioButton:disabled {{ color: {DISABLED_TEXT}; }}
QCheckBox::indicator, QTreeView::indicator {{
    width: 14px; height: 14px; border-radius: 4px; border: 1px solid #454545; background: {INPUT_BG};
}}
QCheckBox::indicator:hover, QTreeView::indicator:hover {{ border-color: #6a6a6a; }}
QCheckBox::indicator:checked, QTreeView::indicator:checked {{
    background: {ACCENT}; border-color: {ACCENT}; image: url("@icons/check.svg");
}}
QCheckBox::indicator:disabled, QTreeView::indicator:disabled {{ background: {DISABLED_BG}; border-color: {BORDER}; }}
QCheckBox::indicator:checked:disabled, QTreeView::indicator:checked:disabled {{
    background: {ACCENT_DIM}; border-color: {ACCENT_DIM};
}}
QRadioButton::indicator {{
    width: 14px; height: 14px; border-radius: 8px; border: 1px solid #454545; background: {INPUT_BG};
}}
QRadioButton::indicator:hover {{ border-color: #6a6a6a; }}
QRadioButton::indicator:checked {{
    width: 6px; height: 6px; border: 5px solid {ACCENT}; background: white;
}}
QRadioButton::indicator:checked:disabled {{ border-color: {ACCENT_DIM}; background: #8a8a8a; }}

QSlider::groove:horizontal {{ height: 4px; background: {BORDER_STRONG}; border-radius: 2px; }}
QSlider::sub-page:horizontal {{ background: {ACCENT}; border-radius: 2px; }}
QSlider::handle:horizontal {{
    width: 14px; height: 14px; margin: -5px 0; border-radius: 7px; background: #f4f4f4;
}}
QSlider::handle:horizontal:hover {{ background: #ffffff; }}
QSlider::sub-page:horizontal:disabled {{ background: {ACCENT_DIM}; }}
QSlider::handle:horizontal:disabled {{ background: #4a4a4a; }}

/* lists, logs: part of the island, no box of their own ------------------------- */
QTreeView, QListView {{ background: transparent; border: none; padding: 0; outline: 0; }}
QTreeView::item, QListView::item {{ padding: 4px 2px; border: none; }}
QTreeView::item:hover, QListView::item:hover {{ background: {DISABLED_BG}; }}
QTreeView::item:selected, QListView::item:selected {{ background: {ACCENT_WASH}; }}
QHeaderView {{ background: transparent; }}
QHeaderView::section {{
    background: transparent; color: {TEXT_FAINT}; border: none;
    border-bottom: 1px solid {BORDER}; padding: 5px 6px; font-weight: 500;
}}
QPlainTextEdit, QTextEdit {{
    background: {WINDOW_BG}; color: #b4b4b4; border: none; border-radius: 10px;
    padding: 6px; selection-background-color: {ACCENT};
}}

QScrollBar:vertical {{ background: transparent; width: 10px; margin: 2px; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px; }}
QScrollBar::handle:vertical {{ background: {BORDER_STRONG}; border-radius: 3px; min-height: 32px; }}
QScrollBar::handle:horizontal {{ background: {BORDER_STRONG}; border-radius: 3px; min-width: 32px; }}
QScrollBar::handle:hover {{ background: #4a4a4a; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: none; }}

/* text over the 3D views: no boxes ---------------------------------------------- */
QFrame#hud {{ background: transparent; border: none; }}
QFrame#hud QLabel {{ background: transparent; color: {TEXT_MUTED}; }}
QLabel#legendCard {{
    background: {POPUP_BG}; border: 1px solid {BORDER_STRONG}; border-radius: 10px;
    padding: 10px 12px; color: #c6c6c6;
}}
QToolButton#legendButton {{
    background: transparent; border: none; border-radius: 8px; padding: 5px 10px;
    color: {TEXT_MUTED};
}}
QToolButton#legendButton:hover {{ background: {INPUT_BG}; color: {TEXT}; }}
QToolButton#legendButton:checked {{ background: {INPUT_BG}; color: {TEXT}; }}
QFrame#bottomBar {{ background: {WINDOW_BG}; border-top: 1px solid {BORDER}; }}
"""


class ComboBox(QtWidgets.QComboBox):
    """Dropdown whose list is a compact rounded menu: it opens just under the button, as
    wide as the button, and scrolls instead of covering the page."""

    MAX_VISIBLE = 8

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setItemDelegate(QtWidgets.QStyledItemDelegate(self))   # lets the sheet style rows
        self.setMaxVisibleItems(self.MAX_VISIBLE)
        self.view().setTextElideMode(QtCore.Qt.TextElideMode.ElideRight)
        popup = self.view().window()
        popup.setWindowFlags(QtCore.Qt.WindowType.Popup | QtCore.Qt.WindowType.FramelessWindowHint
                             | QtCore.Qt.WindowType.NoDropShadowWindowHint)
        popup.setAttribute(QtCore.Qt.WidgetAttribute.WA_TranslucentBackground)   # round corners

    def showPopup(self) -> None:
        super().showPopup()
        popup = self.view().window()
        below = self.mapToGlobal(QtCore.QPoint(0, self.height())).y()
        gap = 4 if popup.y() >= below - 2 else -4      # under the button, or above it
        popup.setFixedWidth(self.width())
        popup.move(self.mapToGlobal(QtCore.QPoint(0, 0)).x(), popup.y() + gap)


class TabStrip(QtWidgets.QTabBar):
    """Folder tabs that sit on top of an island (``tabbed_island``) and switch the pages
    of a QTabWidget inside it, both ways. The current tab is drawn as part of the island."""

    def __init__(self, tabs: QtWidgets.QTabWidget, parent=None):
        super().__init__(parent)
        self.setObjectName("tabStrip")
        self.setDrawBase(False)
        self.setExpanding(False)
        self.setUsesScrollButtons(False)
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.NoFocus)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        for index in range(tabs.count()):
            self.addTab(tabs.tabText(index))
        tabs.tabBar().hide()
        self.setCurrentIndex(tabs.currentIndex())
        self.currentChanged.connect(tabs.setCurrentIndex)
        tabs.currentChanged.connect(self.setCurrentIndex)
        self.setMouseTracking(True)
        self._hovered = -1

    fill = False          # the tabs share the whole width (see ``tabbed_island``)
    TOP_RADIUS = 10       # the current tab's round top corners
    FOOT = 8              # ... and the fillets where its sides meet the island

    def sizeHint(self) -> QtCore.QSize:
        size = super().sizeHint()
        extra = 0 if self.fill else self.FOOT        # room for the last tab's foot
        return QtCore.QSize(size.width() + extra, size.height())

    minimumSizeHint = sizeHint

    def mouseMoveEvent(self, event) -> None:
        super().mouseMoveEvent(event)
        self._set_hovered(self.tabAt(event.position().toPoint()))

    def leaveEvent(self, event) -> None:
        super().leaveEvent(event)
        self._set_hovered(-1)

    def _set_hovered(self, index: int) -> None:
        if index != self._hovered:
            self._hovered = index
            self.update()

    def paintEvent(self, event) -> None:
        """Drawn by hand: a style sheet cannot make the outward fillets at the foot."""
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        current = self.currentIndex()
        if current >= 0:
            rect = self.tabRect(current)
            left, right = rect.left() + 0.5, rect.right() + 0.5
            top, bottom = rect.top() + 0.5, self.height() - 0.5
            r, f = self.TOP_RADIUS, self.FOOT
            flush_left = rect.left() <= 0            # on the island's edge: no foot
            flush_right = self.fill and current == self.count() - 1
            if flush_right:
                right = self.width() - 0.5
            start = left if flush_left else left - f
            end = right if flush_right else right + f
            outline = QtGui.QPainterPath()
            if flush_left:
                outline.moveTo(left, bottom + 1)
            else:
                outline.moveTo(start, bottom)
                outline.quadTo(left, bottom, left, bottom - f)
            outline.lineTo(left, top + r)
            outline.quadTo(left, top, left + r, top)
            outline.lineTo(right - r, top)
            outline.quadTo(right, top, right, top + r)
            if flush_right:
                outline.lineTo(right, bottom + 1)
            else:
                outline.lineTo(right, bottom - f)
                outline.quadTo(right, bottom, end, bottom)
            fill = QtGui.QPainterPath(outline)
            fill.lineTo(end, bottom + 1)
            fill.lineTo(start, bottom + 1)
            fill.closeSubpath()
            painter.fillPath(fill, QtGui.QColor(CARD_BG))
            painter.setPen(QtGui.QPen(QtGui.QColor(BORDER), 1))
            painter.drawPath(outline)
        font = self.font()
        font.setWeight(QtGui.QFont.Weight.Medium)
        painter.setFont(font)
        for index in range(self.count()):
            lit = index == current or index == self._hovered
            colour = TEXT if lit else TEXT_FAINT
            if not self.isTabEnabled(index):
                colour = "#3a3a3a"                  # locked (the robot is moving)
            painter.setPen(QtGui.QColor(colour))
            painter.drawText(self.tabRect(index), QtCore.Qt.AlignmentFlag.AlignCenter,
                             self.tabText(index))


class _TabbedBox(QtWidgets.QWidget):
    """Keeps a filling tab strip as wide as the island under it."""

    strip: QtWidgets.QTabBar | None = None

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if self.strip is not None:
            self.strip.resize(self.width(), self.strip.height())


def tabbed_island(strip: QtWidgets.QTabBar, island: QtWidgets.QFrame,
                  corner: QtWidgets.QWidget | None = None,
                  fill: bool = False) -> QtWidgets.QWidget:
    """``strip`` above ``island`` (a QFrame#island), the current tab joined to it.
    ``corner`` fills the rest of the tab row, to the right of the tabs. With ``fill`` the
    tabs share the island's whole width instead, the last one ending at its right edge."""
    box = _TabbedBox()
    if fill:
        strip.fill = True
        strip.setExpanding(True)
        box.strip = strip
    strip.setParent(box)
    strip.ensurePolished()
    strip.adjustSize()
    strip.move(0, 0)             # the first tab continues the island's left edge
    layout = QtWidgets.QVBoxLayout(box)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(0)
    # the strip overlaps the island by its outline, so the current tab covers that line
    row = QtWidgets.QHBoxLayout()
    row.setContentsMargins(strip.width(), 0, 0, 0)
    row.addStrut(strip.height() - 1)
    if corner is not None:
        row.addWidget(corner)
    layout.addLayout(row)
    layout.addWidget(island, 1)
    strip.raise_()

    def join(index: int) -> None:
        # under the first tab the island's corner is square, so the edge runs straight up
        island.setProperty("flush", index == 0)
        island.setProperty("flushRight", fill and index == strip.count() - 1)
        island.style().unpolish(island)
        island.style().polish(island)

    strip.currentChanged.connect(join)
    join(strip.currentIndex())
    return box


class _GripHandle(QtWidgets.QSplitterHandle):
    """Splitter handle that shows three dots, so it reads as something to drag."""

    def enterEvent(self, event) -> None:
        super().enterEvent(event)
        self.update()

    def leaveEvent(self, event) -> None:
        super().leaveEvent(event)
        self.update()

    def paintEvent(self, event) -> None:
        if not self.isEnabled():
            return                                   # locked: nothing to grab
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        painter.setBrush(QtGui.QColor(TEXT if self.underMouse() else TEXT_FAINT))
        centre = QtCore.QPointF(self.width() / 2, self.height() / 2)
        for step in (-1, 0, 1):
            painter.drawEllipse(centre + QtCore.QPointF(0, 7 * step), 1.5, 1.5)


class GripSplitter(QtWidgets.QSplitter):
    """Splitter whose handles show three dots (see ``_GripHandle``)."""

    def createHandle(self) -> QtWidgets.QSplitterHandle:
        return _GripHandle(self.orientation(), self)


def match_title_bar(window: QtWidgets.QWidget) -> bool:
    """Colour the Windows title bar like the backdrop, so the window reads as one surface.

    Windows 11 only (older Windows gets its dark title bar; other systems are left alone).
    Call it once the window has been shown.
    """
    import sys

    if sys.platform != "win32":
        return False
    try:
        import ctypes

        colour = QtGui.QColor(WINDOW_BG)
        text = QtGui.QColor(TEXT_MUTED)
        hwnd = ctypes.c_void_p(int(window.winId()))
        set_attribute = ctypes.windll.dwmapi.DwmSetWindowAttribute

        def put(attribute: int, value: int) -> int:
            data = ctypes.c_int(value)
            return set_attribute(hwnd, attribute, ctypes.byref(data), ctypes.sizeof(data))

        def colorref(c: QtGui.QColor) -> int:
            return c.red() | (c.green() << 8) | (c.blue() << 16)

        put(20, 1)                                   # dark title bar (Windows 10 and 11)
        done = put(35, colorref(colour)) == 0        # caption colour (Windows 11)
        put(34, colorref(QtGui.QColor(BORDER)))      # window outline
        put(36, colorref(text))                      # title text
        return done
    except Exception:
        return False


class _Pin(QtCore.QObject):
    """Keeps an overlay in a corner of its parent as either changes size."""

    def __init__(self, child: QtWidgets.QWidget, corner: str, margin: int):
        super().__init__(child)
        self._child, self._corner, self._margin = child, corner, margin
        child.parentWidget().installEventFilter(self)
        child.installEventFilter(self)

    def eventFilter(self, obj, event) -> bool:
        kind = event.type()
        if obj is self._child and kind == QtCore.QEvent.Type.LayoutRequest:
            self._child.adjustSize()
            self.place()
        elif kind in (QtCore.QEvent.Type.Resize, QtCore.QEvent.Type.Show):
            self.place()
        return False

    def place(self) -> None:
        child, parent, m = self._child, self._child.parentWidget(), self._margin
        x = m if "left" in self._corner else parent.width() - child.width() - m
        y = m if "top" in self._corner else parent.height() - child.height() - m
        child.move(x, y)
        child.raise_()


def pin(child: QtWidgets.QWidget, parent: QtWidgets.QWidget, corner: str = "top-left",
        margin: int = 12) -> QtWidgets.QWidget:
    """Float ``child`` over ``parent`` in a corner ("top-left", "bottom-right", ...)."""
    child.setParent(parent)
    child.adjustSize()
    _Pin(child, corner, margin).place()
    child.show()
    return child


class LegendOverlay(QtWidgets.QWidget):
    """A small "Legend" pill for a 3D view; a click opens a card with ``html`` above it."""

    def __init__(self, html: str, align: str = "left", parent=None):
        super().__init__(parent)
        side = (QtCore.Qt.AlignmentFlag.AlignRight if align == "right"
                else QtCore.Qt.AlignmentFlag.AlignLeft)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        self.card = QtWidgets.QLabel(html)
        self.card.setObjectName("legendCard")
        self.card.setWordWrap(True)
        self.card.setTextFormat(QtCore.Qt.TextFormat.RichText)
        self.card.setFixedWidth(380)
        self.card.hide()
        self.button = QtWidgets.QToolButton()
        self.button.setObjectName("legendButton")
        self.button.setText("Legend")
        self.button.setCheckable(True)
        self.button.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.button.setToolTip("Colours and mouse / trackpad controls of this view")
        self.button.toggled.connect(self._toggle)
        layout.addWidget(self.card, 0, side)
        layout.addWidget(self.button, 0, side)

    def _toggle(self, open_: bool) -> None:
        self.card.setVisible(open_)
        self.button.setText("Hide legend" if open_ else "Legend")


def swatch(colour: str, text: str) -> str:
    """Rich-text colour dot followed by ``text``, for legends."""
    return f"<span style='color:{colour}'>●</span>&nbsp;{text}"


INFO_POPUP_WIDTH = 300


class InfoButton(QtWidgets.QToolButton):
    """Small round "i": a click (or hovering) shows ``text``. Hidden while it has no text.

    Give it a parent: without one, showing it would open a window of its own.
    """

    def __init__(self, parent: QtWidgets.QWidget, text: str = ""):
        super().__init__(parent)
        self.setObjectName("infoButton")
        self.setText("i")
        self.setFixedSize(18, 18)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.NoFocus)
        self.clicked.connect(self.show_info)
        self.text_shown = ""
        self.set_text(text)

    def set_text(self, text: str) -> None:
        self.text_shown = text
        self.setToolTip(text)
        self.setVisible(bool(text))

    def show_info(self) -> None:
        flags = (QtCore.Qt.WindowType.Popup | QtCore.Qt.WindowType.FramelessWindowHint
                 | QtCore.Qt.WindowType.NoDropShadowWindowHint)
        popup = QtWidgets.QWidget(self.window(), flags)     # closes on a click anywhere else
        popup.setAttribute(QtCore.Qt.WidgetAttribute.WA_TranslucentBackground)   # round corners
        popup.setAttribute(QtCore.Qt.WidgetAttribute.WA_DeleteOnClose)
        outer = QtWidgets.QVBoxLayout(popup)
        outer.setContentsMargins(0, 0, 0, 0)
        card = QtWidgets.QFrame()
        card.setObjectName("infoPopup")
        outer.addWidget(card)
        layout = QtWidgets.QVBoxLayout(card)
        layout.setContentsMargins(12, 10, 12, 10)
        label = QtWidgets.QLabel(self.text_shown)
        label.setWordWrap(True)
        label.setFixedWidth(INFO_POPUP_WIDTH - 24)
        layout.addWidget(label)
        popup.adjustSize()
        corner = self.mapToGlobal(QtCore.QPoint(self.width() - popup.width(), self.height() + 6))
        left = self.window().mapToGlobal(QtCore.QPoint(8, 0)).x()
        popup.move(max(corner.x(), left), corner.y())
        popup.show()


class Section(QtWidgets.QFrame):
    """Flat section of a side page: a title row, the content (``body``) and a hairline.

    A click on the title folds the content away. ``info`` puts an "i" beside the title.
    """

    def __init__(self, title: str, info: str = "", collapsed: bool = False, parent=None):
        super().__init__(parent)
        self.setObjectName("section")
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(2, 0, 2, 0)
        layout.setSpacing(0)
        self.header = QtWidgets.QToolButton(self)
        self.header.setText(title)
        self.header.setCheckable(True)
        set_role(self.header, "section")
        self.header.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.header.setFocusPolicy(QtCore.Qt.FocusPolicy.NoFocus)
        self.header.setToolButtonStyle(QtCore.Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.header.setIconSize(QtCore.QSize(12, 12))
        self.header.setToolTip("Click to fold or unfold this section")
        self.header.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding,
                                  QtWidgets.QSizePolicy.Policy.Fixed)
        self.info = InfoButton(self, info)
        row = QtWidgets.QHBoxLayout()
        row.setContentsMargins(0, 0, 2, 0)
        row.setSpacing(6)
        row.addWidget(self.header, 1)
        row.addWidget(self.info)
        self.body = QtWidgets.QWidget(self)
        layout.addLayout(row)
        layout.addWidget(self.body)
        self.header.toggled.connect(self._apply)
        self.header.setChecked(not collapsed)
        self._apply(not collapsed)

    @property
    def collapsed(self) -> bool:
        return not self.header.isChecked()

    def set_collapsed(self, collapsed: bool) -> None:
        self.header.setChecked(not collapsed)

    def set_info(self, text: str) -> None:
        self.info.set_text(text)

    def _apply(self, open_: bool) -> None:
        self.body.setVisible(open_)
        icon = "chevron-down.svg" if open_ else "chevron-right.svg"
        self.header.setIcon(QtGui.QIcon(str(ASSETS / "icons" / icon)))

    def vbox(self, spacing: int = 8) -> QtWidgets.QVBoxLayout:
        """A vertical layout for the content."""
        layout = QtWidgets.QVBoxLayout(self.body)
        layout.setContentsMargins(0, 0, 0, 14)
        layout.setSpacing(spacing)
        return layout

    def form(self) -> QtWidgets.QFormLayout:
        """A label / field form for the content."""
        form = QtWidgets.QFormLayout(self.body)
        form.setContentsMargins(0, 0, 0, 14)
        form.setFieldGrowthPolicy(QtWidgets.QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignLeft
                               | QtCore.Qt.AlignmentFlag.AlignVCenter)
        form.setHorizontalSpacing(12)
        form.setVerticalSpacing(8)
        return form
