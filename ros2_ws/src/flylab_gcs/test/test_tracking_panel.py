import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PyQt5.QtWidgets import QApplication, QLabel
from flylab_gcs.algo_output_panel import _Section
from flylab_gcs.panel_sections import SECTIONS


def test_tracking_metrics():
    app = QApplication.instance() or QApplication([])
    for src in ('seg', 'detect', 'obb', 'pose', 'face', 'track'):
        section = _Section(SECTIONS[src])
        data = dict(src=src, sel=1, state='SEARCH', track_state='SEARCH', items=[], count=0)
        entry = dict(t=1, data=data)
        section.update_entry(entry, 1)
        assert '重新搜索' in section.title()
        data['perf'] = dict(fps=25, infer_ms=8, reid=1, reid_ms=3, motion_ms=1,
                            gallery=2, missed=9, crops=2)
        section.update_entry(entry, 1)
        data.update(state='TRACK', track_state='TRACK')
        data['perf'].update(missed=0, similarity=0.81)
        section.update_entry(entry, 1)
        assert '追踪中' in section.title()
        for label in section.findChildren(QLabel):
            assert not any(key in label.text() for key in ('FPS', '特征库', '0.81'))


def test_profile_control():
    from PyQt5.QtWidgets import QComboBox
    from flylab_gcs.algo_output_panel import AlgoOutputPanel
    app = QApplication.instance() or QApplication([])
    events = []
    panel = AlgoOutputPanel(lambda: {}, lambda k, v: events.append((k, v)))
    assert ('track_profile', 'standard') in events
    ctrl = panel._controls['track_profile']
    combo = ctrl.box.findChild(QComboBox)
    assert combo.currentText() == '标准'
    for src in ('detect', 'seg', 'obb', 'pose', 'face', 'track'):
        panel.set_active([src])
        assert not ctrl.box.isHidden()
    for value, label in ctrl.param.choices.items():
        combo.activated[str].emit(label)
        assert events[-1] == ('track_profile', value)
    panel.set_active([])
    assert ctrl.box.isHidden()
    panel.deleteLater()
    app.processEvents()


def test_shared_tracking_status():
    for src in ('detect', 'seg', 'obb', 'pose', 'face', 'track'):
        title = SECTIONS[src]['title_fn']
        assert '目标丢失' in title(dict(src=src, track_state='LOST', state='TRACK'))
        assert '重新搜索' in title(dict(src=src, track_state='SEARCH'))
    assert '追踪中' in SECTIONS['track']['title_fn'](dict(state='TRACK'))


def test_template_response():
    from flylab_gcs.panel_sections import HIDE_ROW, _track_fields
    data = dict(backend='ortrack', state='TRACK', sim=0.72, sel=1)
    assert _track_fields(data)['相似度'] is HIDE_ROW
    assert _track_fields(data)['模板响应'] == '0.72'
    assert 'ORTrack' in SECTIONS['track']['title_fn'](data)
    data.update(state='IDLE', sel=0)
    assert _track_fields(data)['模板响应'] is HIDE_ROW


def test_bbox_publishes_only_roi():
    from unittest.mock import Mock, call
    from flylab_gcs.main_window import MainWindow

    window = Mock()
    MainWindow._on_track_bbox(window, 12, 34, 56, 78)
    assert window.node.method_calls == [call.publish_track_roi(12, 34, 56, 78)]
    MainWindow._on_cancel_select(window)
    assert window.node.method_calls[1:] == [
        call.publish_vision_select_reset(), call.publish_track_roi_reset()]


def test_cancel_visibility():
    from flylab_gcs.algo_output_panel import AlgoOutputPanel
    app = QApplication.instance() or QApplication([])
    panel = AlgoOutputPanel(lambda: {}, lambda k, v: None)
    assert panel._foot_row.isHidden()
    for key in ('detect', 'seg', 'obb', 'pose', 'face', 'track'):
        panel.set_active(['wilor', key])
        assert not panel._foot_row.isHidden()
        panel.set_active(['wilor'])
        assert panel._foot_row.isHidden()
    panel.set_active([])
    assert panel._foot_row.isHidden()
    panel.deleteLater()
    app.processEvents()
