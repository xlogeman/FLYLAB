"""手电筒在通用灯具面板上增加光锥角和色温。"""
from .light import LightPanel


class FlashlightPanel(LightPanel):
    fields = {**LightPanel.fields, 'outer_cone_angle': '光角', 'temperature': '色温'}
    steps = {**LightPanel.steps, 'outer_cone_angle': 1, 'temperature': 100}
