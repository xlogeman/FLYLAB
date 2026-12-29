"""云台、外设与手动遥控共用的按钮样式。"""

CONTROL_BUTTON = """
QPushButton {
    font-size: 11px;
    padding: 2px 6px;
    border: 1px solid #bbb;
    border-radius: 4px;
    background-color: #f6f6f6;
    color: #333;
}
QPushButton:hover { background-color: #e8e8e8; }
QPushButton:pressed { background-color: #ddd; }
QPushButton:disabled { color: #aaa; background-color: #eee; }
QPushButton:checked { background-color: #2d8a3e; color: white; }
"""


def mode_button_style(color=None):
    # 菜单箭头使用 Qt 原生绘制，右侧留出独立空间。
    style = CONTROL_BUTTON + """
    QPushButton { padding-right: 18px; }
    QPushButton::menu-indicator { subcontrol-origin: padding; subcontrol-position: center right; }
    """
    if color:
        style += f'QPushButton, QPushButton:hover, QPushButton:pressed, QPushButton:disabled {{ background-color: {color}; color: white; }}'
    return style


def bold_panel_title(box):
    box.setProperty('panelHeading', True)
    box.setStyleSheet('QGroupBox[panelHeading="true"] { font-weight: bold; }')
