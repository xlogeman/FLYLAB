"""设备专属内容与操作按钮的公共接口。"""
from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget


class DevicePanel(QWidget):
    """子类向 content 添加控件，向 actions 添加按钮。分离由槽位负责。"""

    properties_requested = pyqtSignal(dict)
    # 一次性动作请求 (动作名, 参数)。实例绑定由槽位完成，面板内不碰 RPC。
    action_requested = pyqtSignal(str, dict)
    actions_on_right = False

    def __init__(self, parent):
        super().__init__(parent)
        self.content = QVBoxLayout(self)
        self.content.setContentsMargins(0, 0, 0, 0)
        # 与内容区同属槽位，允许内容区使用整行宽度。
        self.action_bar = QWidget(parent)
        self.actions = QHBoxLayout(self.action_bar)
        self.actions.setContentsMargins(0, 0, 0, 0)

    def update_status(self, slot):
        """每次在线轮询调用。只同步变化的状态，保留用户输入。"""

    def update_properties(self, properties, capabilities):
        """同步实际值和本次挂载的能力声明，查询失败时对应参数为 None。"""

    def on_action_finished(self, action):
        """动作 RPC 收尾 (无论成败)，子类在此释放在途状态。"""

    def set_online(self, online):
        self.setEnabled(online)
        self.action_bar.setEnabled(online)

    def dispose(self):
        """实例移除或地面站关闭时，子类在此停止定时器、断开外部信号。"""
