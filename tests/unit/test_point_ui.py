from types import SimpleNamespace
from unittest.mock import Mock
import json
import yaml
import numpy as np
import pytest
from br_bringup import point_ui as ui, menu
from br_bringup.geometry import pose, digest
from br_bringup.survey import transform, operation_table


NAMES = ('blue_ground1 G_ramp_in L1_ramp_out L1_private_N L1_private_S '
         'L1_public_N L1_public_S L2_NW_work L2_NE_work L2_SW_work L2_SE_work blue_l1 L1_climb_in').split()


@pytest.mark.parametrize('number,name', enumerate(NAMES, 1))
def test_fixed(number, name):
    reply = SimpleNamespace(names=[name],keys=[4],scans=[6],poses=np.eye(4).flatten())
    client = Mock(return_value=reply)
    assert name in ui.action(str(number), ui.tasks(), client, None)
    client.assert_called_once_with('record', name)


def test_commands(monkeypatch):
    client = Mock(return_value=SimpleNamespace(key_count=6, names=['L2_SE_work'], keys=[4],scans=[6],
                                               poses=np.eye(4).flatten()))
    save = Mock()
    slots = ui.tasks()
    for key in ('14','Via_01','-1','1.0'):
        ui.action(key, slots, client, save)
    client.assert_not_called()
    ui.action('S', slots, client, save)
    save.assert_called_once()
    ui.action('S', slots, Mock(return_value=SimpleNamespace(key_count=0)), save)
    save.assert_called_once()
    for key,confirm,expected in [('R','','list'),('R','REPLACE','replace'),('D','DELETE','delete')]:
        inputs = iter(['11',confirm])
        monkeypatch.setattr('builtins.input',lambda _:next(inputs))
        ui.action(key, slots, client, save)
        assert client.call_args.args[0] == expected
        if confirm:
            assert client.call_args.args[1] == 'L2_SE_work'


def test_import_parking(tmp_path,monkeypatch):
    site = tmp_path/'maps/school'
    site.mkdir(parents=True)
    field = tmp_path/'field'
    field.mkdir()
    (site/'map.pcd').write_bytes(b'test')
    fm = [2.,-1.,0.,0.,0.,.4]
    (site/'alignment.yaml').write_text(yaml.safe_dump(dict(
        map_sha256=digest(site/'map.pcd'),field_from_map=fm)))
    mb = pose([1.,.3,.9,.02,.03,.45])
    for key in ('UP_WS','BR_SITE','BR_TEAM','BR_START','BR_MAX_ERROR'):
        monkeypatch.setenv(key,dict(UP_WS=str(tmp_path),BR_SITE='school',BR_TEAM='blue',
                                   BR_START='ground1',BR_MAX_ERROR='.03')[key])
    monkeypatch.setattr('sys.argv',['menu','field'])
    (field/'start_poses.yaml').write_text('{}')
    graph = field/'topology_map.json'
    for name in NAMES[3:11]:
        (site/'waypoints.yaml').write_text(yaml.safe_dump(dict(
            frame='map',points={name:dict(map_from_base=mb.tolist())})))
        (field/'catalog.yaml').write_text(yaml.safe_dump(dict(targets={name:[0.]*6})))
        graph.write_text('{"nodes":{},"edges":[]}')
        replies=iter(['7','1','ADD','7','1','UPDATE','0'])
        monkeypatch.setattr('builtins.input',lambda _:next(replies))
        menu.main()
        data=json.loads(graph.read_text())
        item=data['nodes'][name]
        assert item['transit']=='stop' and not operation_table(data,{})
        np.testing.assert_allclose(transform(item),pose(fm)@mb,atol=1e-8)


def test_display(capsys):
    matrix = pose([1., -.4, .6, 0., 0., np.pi/2]).flatten()
    result = SimpleNamespace(frame='map', key_count=14, loop_count=2, latest_stamp=6.,
        names=['B'], keys=[8], scans=[5], stamps=[4.], poses=matrix, current_pose=matrix,
        stationary_error='Stale scan', window_scans=6)
    text = ui.summary(result)
    assert '数据过期' in text and '#13' in text and '回环 2' in text
    ui.details(result, ui.tasks())
    row = capsys.readouterr().out
    assert '#8' in row and 'Yaw +90.00°' in row and '-0.400' in row
