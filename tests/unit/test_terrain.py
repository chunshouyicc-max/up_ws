import numpy as np
import pytest
from br_bringup import terrain as t
from br_bringup.mission_route import plan, Follower


def test_detour_and_gap():
    cost = np.ones((t.SIZE, t.SIZE))
    cost[228:254, 235:245] = np.inf
    grid = dict(free=np.isfinite(cost), cost=cost)
    a, b = [-1, 0, 0, 0], [1, 0, 0, 0]
    path = t.path(grid, a, b)
    assert len(path) > 2
    for u, v in zip(path, path[1:]):
        assert t.safe_line(grid["free"], t.cell(u[:2]), t.cell(v[:2]))
    cost[240, :] = np.inf
    grid["free"] = np.isfinite(cost)
    assert t.path(grid, a, b) is None


def test_ramp_rejects_missing_floor_and_steps():
    x, y = np.mgrid[0:3.01:0.025, -0.6:0.61:0.025].reshape(2, -1)
    z = np.clip((x - 0.5) * 0.3, 0, 0.6)
    points = np.c_[x, y, z]
    a, b = [0.0, 0.0, 0.0, 0.0], [3.0, 0.0, 0.6, 0.0]
    u = np.arange(0.5, 3.0, 0.5)
    trace = np.c_[u, u * 0, (u - 0.5) * 0.3]

    def ramp(pc):
        return t.ramp(trace, a, b, pc, [0.35] * 4)

    line = ramp(points)
    assert len(line) > 50
    for broken in (
        points[abs(x - 1.5) > 0.2],
        np.c_[x, y, np.round(z, 1)],
        np.vstack([points, [1.5, 0, 1.3]]),
    ):
        with pytest.raises(ValueError):
            ramp(broken)
    edge = dict(kind="up", src="2", dst="3", path=line, seconds=20)
    data = dict(nodes={"3": {"pose": b}}, edges=[edge])
    with pytest.raises(ValueError):
        plan(data, "3", "2")
    for p, obs in [([0.0, 0.15, 0.0, 0.0], np.empty((0, 2))), (a, np.array([[0.31, 0.0]]))]:
        with pytest.raises(ValueError):
            Follower(data, {}, [edge]).step(np.array(p), 0.0, obs, 0.0, 0.0)


def test_no_geometry():
    with pytest.raises(ValueError):
        t.align(
            np.zeros((200, 3)),
            {"blue_ground1": np.eye(4)},
            {"l1": {"z": 0.6}, "l2": {"z": 0.9, "bounds": [-1.5] * 2 + [1.5] * 2}},
            "blue",
            None,
            0.03,
        )


def test_stale_route_and_wrong_team(tmp_path):
    import json
    from br_bringup.compile_field import load, signature, digest

    folder = tmp_path / "maps/school"
    build = folder / "routes-session"
    build.mkdir(parents=True)
    (folder / "map.pcd").write_bytes(b"original")
    np.savez(build / "layers.npz", free=np.ones((2, 2)))
    graph = dict(
        site="school",
        team="blue",
        inputs=signature(tmp_path, "school", "blue"),
        layers_sha256=digest(build / "layers.npz"),
    )
    (build / "graph.json").write_text(json.dumps(graph))
    assert load(tmp_path, "school", "blue", build) == graph
    with pytest.raises(ValueError):
        load(tmp_path, "school", "red", build)
    (folder / "map.pcd").write_bytes(b"different")
    with pytest.raises(ValueError):
        load(tmp_path, "school", "blue", build)


def test_step_is_not_ramp_and_terminal_is_not_transit():
    nodes = {k: dict(level="l1") for k in ["3", "13", "4"]}
    nodes["8"] = dict(level="l2")
    bad = dict(src="13", dst="8", seconds=1, kind="flat", path=[])
    with pytest.raises(ValueError):
        plan(dict(nodes=nodes, edges=[bad]), "13", "8")
    edges = [dict(bad, src=a, dst=b) for a, b in [("3", "13"), ("13", "4")]]
    data = dict(nodes=nodes, edges=edges)
    assert plan(data, "3", "13")
    with pytest.raises(ValueError):
        plan(data, "3", "4")


def test_slice_keeps_lowest_ceiling_per_level():
    model = {'ground': dict(z=0., bounds=[-5,-5,5,5], forbidden=[]),
             'l2': dict(z=.9, bounds=[-5,-5,5,5], forbidden=[])}
    config = dict(team='blue', model=model, footprint=[.35]*4,
                  levels={name: dict(bounds=v['bounds']) for name,v in model.items()})
    xyz = np.array([[1.,0.,z] for z in (0.,.9,2.7)])
    ij = tuple(t.cell([1.,0.]))
    ground = t.layer('ground',config,xyz,xyz)
    top = t.layer('l2',config,xyz,xyz)
    assert ground['solid'][ij] and ground['headroom'][ij] == .9
    assert not top['solid'][ij] and top['headroom'][ij] == pytest.approx(1.8)
    assert np.isnan(top['ceiling'][0,0]) and not top['free'][0,0]
