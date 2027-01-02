import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PyQt5.QtWidgets import QApplication
from flylab_gcs.algo_output_panel import _Section
from flylab_gcs.panel_sections import SECTIONS


def test_tracking_metrics():
    app = QApplication.instance() or QApplication([])
    for src in ('seg', 'detect', 'track'):
        section = _Section(SECTIONS[src])
        data = dict(src=src, sel=1, state='SEARCH', track_state='SEARCH', items=[], count=0)
        entry = dict(t=1, data=data)
        section.update_entry(entry, 1)
        assert '重新搜索' in section.title()
        assert section._perf_label.isHidden()
        data['perf'] = dict(fps=25, infer_ms=8, reid=1, reid_ms=3, motion_ms=1,
                            gallery=2, missed=9, crops=2)
        section.update_entry(entry, 1)
        assert '丢失 9 帧' in section._perf_label.text()
        data.update(state='TRACK', track_state='TRACK')
        data['perf'].update(missed=0, similarity=0.81)
        section.update_entry(entry, 1)
        assert '追踪中' in section.title()
        assert '0.81' in section._perf_label.text()
        data.update(sel=0)
        section.update_entry(entry, 1)
        assert '外观' not in section._perf_label.text()
        section.update_entry(entry, 10)
        assert section._perf_label.isHidden()
        section.deleteLater()
    app.processEvents()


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
    for src in ('detect', 'seg', 'track'):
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
    from flylab_gcs import config
    from flylab_gcs.panel_sections import _performance
    for src in ('detect', 'seg', 'track'):
        title = SECTIONS[src]['title_fn']
        assert '目标丢失' in title(dict(src=src, track_state='LOST', state='TRACK'))
        assert '重新搜索' in title(dict(src=src, track_state='SEARCH'))
        for profile, label in config.TRACK_PROFILE_CHOICES.items():
            perf = dict(profile=profile, fps=20, infer_ms=5)
            assert label in _performance(dict(src=src, perf=perf))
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
