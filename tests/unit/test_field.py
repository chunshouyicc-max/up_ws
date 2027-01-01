import csv
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from br_bringup.geometry import fit, pose, xyzrpy, main, digest, extrinsics

root = Path(__file__).resolve().parents[2]


def sample():
    with (root/'field/points.example.csv').open() as f:
        return list(csv.DictReader(f))


def test_direction():
    t, fit_error, check_error = fit(sample())
    assert max(fit_error,check_error) < 1e-8
    np.testing.assert_allclose(t @ [4,2,.4,1],[-1.5,-1.5,.9,1],atol=1e-8)
    assert abs(xyzrpy(t)[5] + np.pi/2) < 1e-8


def test_collinear():
    data = sample()
    data[-1]['mx'] = '1'
    with pytest.raises(ValueError):
        fit(data)


def test_pose_chain():
    ib, il = extrinsics(yaml.safe_load((root/'field/robot.yaml').read_text()),
                        yaml.safe_load((root/'src/FASTLIO2_ROS2/fastlio2/config/lio.yaml').read_text()))
    fm = fit(sample())[0]
    fb = pose([-2,2,.6,0,0,1.57])
    mi = np.linalg.inv(fm) @ fb @ np.linalg.inv(ib)
    np.testing.assert_allclose(fm@pose(xyzrpy(mi))@ib,fb,atol=1e-8)
    # Reconstruct the sensor origin from the STEP mount, independent of YAML.
    angle = np.deg2rad(15.)
    c, s = np.cos(angle), np.sin(angle)
    front_left, rear_right = -139.294148384984, -139.294148384995
    centre_y = (front_left + rear_right) / 2
    origin = np.array([-159.730064,402.798568,.78408982]) + (47.-25.9171)*np.array([-s,c,0])
    dx,dy,dz = origin - np.array([(-175+165)/2,centre_y-127/2,0])
    bl = np.linalg.inv(ib)@il
    np.testing.assert_allclose(bl[:3,3],np.array([-dx,dz,dy])/1000,atol=5e-7,rtol=0)
    np.testing.assert_allclose(bl[:3,:3],[[c,0,s],[0,1,0],[-s,0,c]],atol=1e-10)
    np.testing.assert_allclose(bl@np.linalg.inv(bl),np.eye(4),atol=1e-10)


def test_bad_alignment(tmp_path,monkeypatch):
    points = tmp_path/'marks.csv'
    points.write_text((root/'field/points.example.csv').read_text().replace('check,4','check,5'))
    monkeypatch.setattr(sys,'argv',['calibrate',str(tmp_path),str(points),'--max-error','0.02'])
    with pytest.raises(SystemExit,match='rejected'):
        main()
    assert not (tmp_path/'alignment.yaml').exists()


def test_save_once(tmp_path,monkeypatch):
    (tmp_path/'map.pcd').write_bytes(b'test')
    monkeypatch.setattr(sys,'argv',['calibrate',str(tmp_path),str(root/'field/points.example.csv'),'--max-error','0.02'])
    main()
    assert yaml.safe_load((tmp_path/'alignment.yaml').read_text())['map_sha256']==digest(tmp_path/'map.pcd')
    with pytest.raises(FileExistsError):
        main()
