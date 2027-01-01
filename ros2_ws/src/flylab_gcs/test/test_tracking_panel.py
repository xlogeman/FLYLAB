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
