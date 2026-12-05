"""Look of the desktop app: one dark theme (palette and style sheet), the bundled fonts
(Inter for the interface, JetBrains Mono for logs and readouts) and a few small widgets
shared by the windows (segmented control, overlays pinned to a corner of a 3D view).

Widgets opt into a style with dynamic properties: ``role`` on labels ("hint", "muted",
"mono"), ``variant`` on buttons ("primary", "success", "warning", "danger").
"""

from __future__ import annotations

from pathlib import Path

from PySide6 import QtCore, QtGui, QtWidgets

ASSETS = Path(__file__).parent / "assets"

# Surfaces, darkest first. The 3D views use VIEWER_BG; everything else sits just above it.
VIEWER_BG = "#0a0a0c"
WINDOW_BG = "#0f0f12"
CARD_BG = "#141417"
INPUT_BG = "#18181c"
HOVER_BG = "#202026"
BORDER = "#222227"
BORDER_STRONG = "#2c2c33"
TEXT = "#ececef"
TEXT_MUTED = "#9a9aa4"
TEXT_FAINT = "#6b6b75"
ACCENT = "#3b82f6"
GREEN = "#4ade80"
AMBER = "#fbbf24"
RED = "#f87171"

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


def set_variant(button: QtWidgets.QAbstractButton, variant: str) -> QtWidgets.QAbstractButton:
    button.setProperty("variant", variant)
    return button


def palette() -> QtGui.QPalette:
    roles = QtGui.QPalette.ColorRole
    colours = {
        roles.Window: WINDOW_BG, roles.WindowText: TEXT,
        roles.Base: INPUT_BG, roles.AlternateBase: CARD_BG,
        roles.Text: TEXT, roles.Button: INPUT_BG, roles.ButtonText: TEXT,
        roles.ToolTipBase: INPUT_BG, roles.ToolTipText: TEXT,
        roles.Highlight: ACCENT, roles.HighlightedText: "#ffffff",
        roles.PlaceholderText: TEXT_FAINT, roles.Link: ACCENT,
        roles.Light: BORDER_STRONG, roles.Midlight: BORDER, roles.Mid: BORDER,
        roles.Dark: "#08080a", roles.Shadow: "#000000",
    }
    result = QtGui.QPalette()
    for role, colour in colours.items():
        result.setColor(role, QtGui.QColor(colour))
    disabled = QtGui.QPalette.ColorGroup.Disabled
    for role in (roles.WindowText, roles.Text, roles.ButtonText):
        result.setColor(disabled, role, QtGui.QColor("#5a5a63"))
    return result


def style_sheet() -> str:
    icons = (ASSETS / "icons").as_posix()
    return STYLE_SHEET.replace("@icons", icons)


def apply_theme(app: QtWidgets.QApplication) -> None:
    app.setStyle("Fusion")
    app.setFont(ui_font())
    app.setPalette(palette())
    app.setStyleSheet(style_sheet())


STYLE_SHEET = f"""
QMainWindow, QDialog {{ background: {WINDOW_BG}; }}
QToolTip {{
    background: {INPUT_BG}; color: {TEXT}; border: 1px solid {BORDER_STRONG};
    border-radius: 6px; padding: 6px 8px;
}}

/* navigation bar ------------------------------------------------------------ */
QFrame#navbar {{ background: {WINDOW_BG}; border-bottom: 1px solid {BORDER}; }}
QLabel#brandMark {{
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #60a5fa, stop:1 #6366f1);
    color: white; border-radius: 6px; font-weight: 700; font-size: 10px;
}}
QLabel#brandName {{ font-weight: 600; font-size: 14px; color: {TEXT}; }}
QLabel#navMessage {{ color: {TEXT_MUTED}; padding-right: 6px; }}
QLabel#chip {{
    background: {CARD_BG}; border: 1px solid {BORDER}; border-radius: 12px;
    padding: 3px 10px; color: {TEXT};
}}
QLabel#banner {{
    background: #2a1214; color: #fecaca; border-bottom: 1px solid #5c1d22;
    padding: 8px 16px; font-weight: 600;
}}

/* segmented control (navigation bar, side panel) ---------------------------- */
QFrame#segmented {{ background: {CARD_BG}; border: 1px solid {BORDER}; border-radius: 8px; }}
QFrame#segmented QPushButton {{
    background: transparent; border: none; border-radius: 6px; padding: 5px 14px;
    color: {TEXT_MUTED}; font-weight: 500; min-height: 18px;
}}
QFrame#segmented QPushButton:hover {{ color: {TEXT}; background: transparent; }}
QFrame#segmented QPushButton:checked {{ background: {HOVER_BG}; color: {TEXT}; }}

/* side panel ---------------------------------------------------------------- */
QFrame#sidebar {{ background: {WINDOW_BG}; }}
QSplitter::handle {{ background: {BORDER}; }}
QTabWidget::pane {{ border: none; }}
QScrollArea {{ background: transparent; border: none; }}

QGroupBox {{
    background: {CARD_BG}; border: 1px solid {BORDER}; border-radius: 10px;
    margin-top: 26px; padding: 8px 4px 4px 4px; font-weight: 600;
}}
QGroupBox::title {{
    subcontrol-origin: margin; subcontrol-position: top left; left: 4px; top: 4px;
    color: {TEXT_MUTED}; font-weight: 600;
}}
QGroupBox QLabel, QGroupBox QCheckBox, QGroupBox QRadioButton {{ font-weight: 400; }}

QFrame#inset {{ background: {WINDOW_BG}; border: 1px solid {BORDER}; border-radius: 8px; }}
QLabel[role="hint"] {{ color: {TEXT_MUTED}; }}
QLabel[role="muted"] {{ color: {TEXT_FAINT}; }}
QLabel[role="mono"] {{ color: #c4c4cc; }}
QToolButton[role="section"] {{
    background: transparent; border: none; color: {TEXT}; font-weight: 600;
    padding: 8px 2px; text-align: left;
}}
QToolButton[role="section"]:hover {{ color: #ffffff; }}

/* buttons ------------------------------------------------------------------- */
QPushButton, QToolButton {{
    background: {INPUT_BG}; color: {TEXT}; border: 1px solid {BORDER_STRONG};
    border-radius: 7px; padding: 6px 12px; font-weight: 500; min-height: 18px;
}}
QToolButton {{ padding: 5px 8px; }}
QPushButton:hover, QToolButton:hover {{ background: {HOVER_BG}; border-color: #3a3a42; }}
QPushButton:pressed, QToolButton:pressed {{ background: #16161a; }}
QPushButton:disabled, QToolButton:disabled {{
    background: {CARD_BG}; color: #55555e; border-color: {BORDER};
}}
QPushButton[variant="primary"] {{ background: {ACCENT}; border-color: {ACCENT}; color: white; }}
QPushButton[variant="primary"]:hover {{ background: #5592f7; border-color: #5592f7; }}
QPushButton[variant="primary"]:pressed {{ background: #2f6fdc; }}
QPushButton[variant="success"] {{ background: #16a34a; border-color: #16a34a; color: white; font-weight: 600; }}
QPushButton[variant="success"]:hover {{ background: #1cb455; border-color: #1cb455; }}
QPushButton[variant="success"]:pressed {{ background: #13893f; }}
QPushButton[variant="warning"] {{ background: #2a2313; border-color: #4d3f18; color: {AMBER}; }}
QPushButton[variant="warning"]:hover {{ background: #352b16; border-color: #62501d; }}
QPushButton[variant="primary"]:disabled, QPushButton[variant="success"]:disabled,
QPushButton[variant="warning"]:disabled {{
    background: {CARD_BG}; color: #55555e; border-color: {BORDER};
}}
QPushButton[variant="danger"] {{
    background: #dc2626; border: 1px solid #ef4444; color: white; border-radius: 9px;
    font-weight: 700; font-size: 15px; letter-spacing: 1px;
}}
QPushButton[variant="danger"]:hover {{ background: #e53a3a; }}
QPushButton[variant="danger"]:pressed {{ background: #b91c1c; }}
QPushButton[variant="danger"]:disabled {{
    background: #1c1012; border-color: #3a1c1f; color: #7a4a4e;
}}

/* inputs -------------------------------------------------------------------- */
QLineEdit, QAbstractSpinBox, QComboBox {{
    background: {INPUT_BG}; color: {TEXT}; border: 1px solid {BORDER_STRONG};
    border-radius: 6px; padding: 4px 8px; min-height: 20px;
    selection-background-color: {ACCENT}; selection-color: white;
}}
QLineEdit:hover, QAbstractSpinBox:hover, QComboBox:hover {{ border-color: #3a3a42; }}
QLineEdit:focus, QAbstractSpinBox:focus, QComboBox:focus {{ border-color: {ACCENT}; }}
QLineEdit:disabled, QAbstractSpinBox:disabled, QComboBox:disabled {{
    background: {CARD_BG}; color: #5a5a63; border-color: {BORDER};
}}
QComboBox QLineEdit {{ background: transparent; border: none; padding: 0; min-height: 0; }}
QAbstractSpinBox {{ padding-right: 22px; }}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{
    subcontrol-origin: border; width: 20px; border: none; background: transparent;
}}
QAbstractSpinBox::up-button {{ subcontrol-position: top right; border-top-right-radius: 6px; }}
QAbstractSpinBox::down-button {{ subcontrol-position: bottom right; border-bottom-right-radius: 6px; }}
QAbstractSpinBox::up-button:hover, QAbstractSpinBox::down-button:hover {{ background: {HOVER_BG}; }}
QAbstractSpinBox::up-arrow {{ image: url("@icons/chevron-up.svg"); width: 10px; height: 10px; }}
QAbstractSpinBox::down-arrow {{ image: url("@icons/chevron-down.svg"); width: 10px; height: 10px; }}
QComboBox {{ padding-right: 24px; }}
QComboBox::drop-down {{
    subcontrol-origin: padding; subcontrol-position: center right; width: 22px; border: none;
}}
QComboBox::down-arrow {{ image: url("@icons/chevron-down.svg"); width: 12px; height: 12px; }}
QComboBox QAbstractItemView {{
    background: {INPUT_BG}; border: 1px solid {BORDER_STRONG}; border-radius: 6px;
    padding: 4px; outline: 0; selection-background-color: {HOVER_BG}; selection-color: {TEXT};
}}

QCheckBox, QRadioButton {{ spacing: 8px; color: {TEXT}; background: transparent; }}
QCheckBox:disabled, QRadioButton:disabled {{ color: #5a5a63; }}
QCheckBox::indicator, QTreeView::indicator {{
    width: 14px; height: 14px; border-radius: 4px; border: 1px solid #3a3a42; background: {INPUT_BG};
}}
QCheckBox::indicator:hover, QTreeView::indicator:hover {{ border-color: #50505a; }}
QCheckBox::indicator:checked, QTreeView::indicator:checked {{
    background: {ACCENT}; border-color: {ACCENT}; image: url("@icons/check.svg");
}}
QCheckBox::indicator:disabled, QTreeView::indicator:disabled {{ background: {CARD_BG}; border-color: {BORDER}; }}
QCheckBox::indicator:checked:disabled, QTreeView::indicator:checked:disabled {{
    background: #24324a; border-color: #24324a;
}}
QRadioButton::indicator {{
    width: 14px; height: 14px; border-radius: 8px; border: 1px solid #3a3a42; background: {INPUT_BG};
}}
QRadioButton::indicator:hover {{ border-color: #50505a; }}
QRadioButton::indicator:checked {{
    width: 6px; height: 6px; border: 5px solid {ACCENT}; background: white;
}}
QRadioButton::indicator:checked:disabled {{ border-color: #24324a; background: #8a8a92; }}

QSlider::groove:horizontal {{ height: 4px; background: {BORDER_STRONG}; border-radius: 2px; }}
QSlider::sub-page:horizontal {{ background: {ACCENT}; border-radius: 2px; }}
QSlider::handle:horizontal {{
    width: 14px; height: 14px; margin: -5px 0; border-radius: 7px; background: #f4f4f5;
}}
QSlider::handle:horizontal:hover {{ background: #ffffff; }}
QSlider::sub-page:horizontal:disabled {{ background: #2a3346; }}
QSlider::handle:horizontal:disabled {{ background: #4a4a52; }}

/* lists, logs --------------------------------------------------------------- */
QTreeView, QListView {{
    background: {WINDOW_BG}; border: 1px solid {BORDER}; border-radius: 8px; padding: 2px;
    outline: 0;
}}
QTreeView::item, QListView::item {{ padding: 4px 2px; border: none; }}
QTreeView::item:hover, QListView::item:hover {{ background: {CARD_BG}; }}
QTreeView::item:selected, QListView::item:selected {{ background: #1b2a44; }}
QHeaderView {{ background: transparent; }}
QHeaderView::section {{
    background: transparent; color: {TEXT_FAINT}; border: none;
    border-bottom: 1px solid {BORDER}; padding: 5px 6px; font-weight: 500;
}}
QPlainTextEdit, QTextEdit {{
    background: {VIEWER_BG}; color: #b9c0cc; border: 1px solid {BORDER}; border-radius: 8px;
    padding: 4px; selection-background-color: {ACCENT};
}}

QScrollBar:vertical {{ background: transparent; width: 10px; margin: 2px; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px; }}
QScrollBar::handle:vertical {{ background: {BORDER_STRONG}; border-radius: 3px; min-height: 32px; }}
QScrollBar::handle:horizontal {{ background: {BORDER_STRONG}; border-radius: 3px; min-width: 32px; }}
QScrollBar::handle:hover {{ background: #3e3e46; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: none; }}

/* overlays on the 3D views -------------------------------------------------- */
QFrame#hud {{
    background: rgba(15, 15, 18, 215); border: 1px solid {BORDER_STRONG}; border-radius: 8px;
}}
QFrame#hud QLabel {{ background: transparent; color: #c4c4cc; }}
QLabel#legendCard {{
    background: rgba(15, 15, 18, 230); border: 1px solid {BORDER_STRONG}; border-radius: 8px;
    padding: 10px 12px; color: #c4c4cc;
}}
QToolButton#legendButton {{
    background: rgba(15, 15, 18, 215); border: 1px solid {BORDER_STRONG}; border-radius: 13px;
    padding: 4px 12px; color: {TEXT_MUTED};
}}
QToolButton#legendButton:hover, QToolButton#legendButton:checked {{ color: {TEXT}; }}
QFrame#bottomBar {{ background: {WINDOW_BG}; border-top: 1px solid {BORDER}; }}
"""


class Segmented(QtWidgets.QFrame):
    """iOS-style segmented control. ``bind`` ties it to a QTabWidget, both ways."""

    current_changed = QtCore.Signal(int)

    def __init__(self, labels: list[str], expand: bool = False, parent=None):
        super().__init__(parent)
        self.setObjectName("segmented")
        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(3, 3, 3, 3)
        layout.setSpacing(2)
        self._group = QtWidgets.QButtonGroup(self)
        self._group.setExclusive(True)
        self.buttons: list[QtWidgets.QPushButton] = []
        for k, label in enumerate(labels):
            button = QtWidgets.QPushButton(label)
            button.setCheckable(True)
            button.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
            button.setFocusPolicy(QtCore.Qt.FocusPolicy.NoFocus)
            self._group.addButton(button, k)
            layout.addWidget(button, 1 if expand else 0)
            self.buttons.append(button)
        if self.buttons:
            self.buttons[0].setChecked(True)
        self._group.idClicked.connect(self.current_changed)

    def set_current(self, index: int) -> None:
        if 0 <= index < len(self.buttons):
            self.buttons[index].setChecked(True)

    def bind(self, tabs: QtWidgets.QTabWidget) -> None:
        tabs.tabBar().hide()
        self.current_changed.connect(tabs.setCurrentIndex)
        tabs.currentChanged.connect(self.set_current)
        self.set_current(tabs.currentIndex())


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

    def __init__(self, html: str, parent=None):
        super().__init__(parent)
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
        layout.addWidget(self.card)
        layout.addWidget(self.button, 0, QtCore.Qt.AlignmentFlag.AlignLeft)

    def _toggle(self, open_: bool) -> None:
        self.card.setVisible(open_)
        self.button.setText("Hide legend" if open_ else "Legend")


def swatch(colour: str, text: str) -> str:
    """Rich-text colour dot followed by ``text``, for legends."""
    return f"<span style='color:{colour}'>●</span>&nbsp;{text}"
