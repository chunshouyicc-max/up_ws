from types import SimpleNamespace
import numpy as np
import pytest
from br_bringup import point_ui as ui
from br_bringup.geometry import pose


@pytest.mark.parametrize('answers, expected', [
    ('6 1', 'blue_ground1'), ('6 3', 'blue_l1'), ('3 2', 'L1_handover'),
    ('3 6', 'L1_tower_NE'), ('4 5', 'L2_SE_work'), ('8 1', 'A_return'),
    ('8 2', 'B'), ('9 custom', 'custom'), ('10 1', 'stored'),
    ('99 1 0 0', None)])
def test_choose(monkeypatch, answers, expected):
    entries = iter(answers.split())
    monkeypatch.setattr('builtins.input', lambda _: next(entries))
    assert ui.point_name('blue_ground1', ['stored']) == expected


def test_red_and_duplicate_names():
    groups = ui.groups('red_l1', ['A','A'])
    assert groups[5][1][0][0] == 'red_l1'
    assert groups[2][1][5][0] == 'L1_tower_NW'
    assert len(groups[9][1]) == 1


def test_display(capsys):
    matrix = pose([1., -.4, .6, 0., 0., np.pi/2]).flatten()
    result = SimpleNamespace(frame='map', key_count=14, loop_count=2, latest_stamp=6.,
        names=['B'], keys=[8], scans=[5], stamps=[4.], poses=matrix, current_pose=matrix,
        stationary_error='Stale scan', window_scans=6)
    text = ui.summary(result)
    assert '数据过期' in text and '#13' in text and '回环 2' in text
    ui.details(result)
    row = capsys.readouterr().out
    assert '#8' in row and 'Yaw +90.00°' in row and '-0.400' in row
