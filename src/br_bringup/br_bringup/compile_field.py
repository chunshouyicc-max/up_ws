"""Produce candidate routes; never change manual alignment or commissioned graphs."""

import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np
import yaml

from . import terrain as tr
from .areas import profile, location
from .geometry import digest, extrinsics, pose
from .point_ui import tasks
from .survey import observed, write_safe


def read(path):
    return yaml.safe_load(path.read_text())


def signature(root, site, team):
    folder = root / "maps" / site
    files = [folder / p for p in ("map.pcd", "poses.txt", "waypoints.yaml", "alignment.yaml")]
    files += [root / "field" / p for p in ("arena_v4.yaml", "robot.yaml", "start_poses.yaml")]
    files += [location(root, site, team), root / "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml"]
    return {str(p.relative_to(root)): digest(p) if p.exists() else None for p in files}


def compile_site(root, site, team, limit, manual=False):
    import open3d as o3d

    folder = root / "maps" / site
    inputs = signature(root, site, team)
    robot = read(root / "field/robot.yaml")
    config = profile(root, site, team, "empty")
    model = read(root / "field/arena_v4.yaml")
    if not config:
        config = dict(
            team=team,
            model=model,
            footprint=robot["footprints"]["empty"],
            levels={k: dict(bounds=model[k]["bounds"]) for k in tr.LEVELS},
        )
    cloud = np.asarray(o3d.io.read_point_cloud(str(folder / "map.pcd")).points)
    cloud = cloud[np.isfinite(cloud).all(axis=1)]
    tr.require(len(cloud) > 100, "无有效点云")
    tr.require(config["footprint"] == [0.35] * 4, "预览当前仅验证 0.70 m 方形空载底盘")
    ib, _ = extrinsics(robot, read(root / "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml"))
    keys = tr.track(folder / "poses.txt", ib)
    marks = observed(folder)
    raw = read(folder / "waypoints.yaml")["points"]
    for key, m in marks.items():
        tr.require(
            m.shape == (4, 4)
            and np.isfinite(m).all()
            and np.allclose(m[3], [0, 0, 0, 1])
            and np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-5)
            and np.linalg.det(m[:3, :3]) > 0,
            "非法停车位 " + key,
        )
    names = [k for k, _ in tasks(team)]
    tr.require(names[0] in marks, "缺少地面启动位")
    prior = (read(root / "field/start_poses.yaml") or {}).get(names[0])
    if manual:
        calibration = read(folder / "alignment.yaml")
        tr.require(
            calibration["map_sha256"] == inputs[str((folder / "map.pcd").relative_to(root))]
            and 0 <= calibration["check_max_m"] <= limit,
            "手动标定不匹配",
        )
        fm = pose(calibration["field_from_map"])
    else:
        from .half_field import automatic
        fm, calibration = automatic(cloud, marks, raw, keys, model, team, prior, limit)
    calibration["map_sha256"] = inputs[str((folder / "map.pcd").relative_to(root))]
    cloud = cloud @ fm[:3, :3].T + fm[:3, 3]
    trace = (fm @ keys)[:, :3, 3]
    grids = {k: tr.layer(k, config, cloud, trace) for k in config["levels"]}
    nodes, edges, issues = {}, [], []
    for i, name in enumerate(names, 1):
        if name not in marks:
            issues.append(f"{i} missing")
            continue
        layer = "ground" if i <= 2 else "l2" if 8 <= i <= 11 else "l1"
        t = fm @ marks[name]
        p = tr.planar(t)
        tr.require(np.isfinite(p).all() and max(map(abs, p[:2])) < 5.6, f"{i} 超出场地")
        good = (
            layer in grids
            and abs(p[2] - model[layer]["z"]) <= 0.08
            and t[2, 2] > 0.99
            and grids[layer]["free"][tuple(tr.cell(p[:2]))]
        )
        nodes[str(i)] = dict(
            name=name,
            level=layer,
            pose=p,
            field_from_base=t.tolist(),
            available=bool(good),
            transit="stop",
        )
        if not good:
            issues.append(f"{i} blocked: floor / support / clearance / rules")

    def add(a, b, kind, line):
        length = float(np.linalg.norm(np.diff(np.array(line)[:, :3], axis=0), axis=1).sum())
        if length < 0.03:
            return
        edges.append(
            dict(
                id=a + "-" + b,
                src=a,
                dst=b,
                kind=kind,
                path=line,
                length=length,
                seconds=length / (0.18 if kind == "up" else 0.45),
            )
        )

    for a, u in nodes.items():
        for b, v in nodes.items():
            if (
                int(a) >= int(b)
                or not (u["available"] and v["available"])
                or u["level"] != v["level"]
            ):
                continue
            line = tr.path(grids[u["level"]], u["pose"], v["pose"])
            if line:
                add(a, b, "flat", line)
    try:
        tr.require(
            all(nodes.get(i, {}).get("available") for i in ("2", "3")), "坡道端点缺失或不可用"
        )
        first, last = [raw[names[i]]["keyframe"] for i in (1, 2)]
        tr.require(0 <= first < last < len(trace), "需顺序记录 2 和 3，两点之间连续上坡")
        line = tr.ramp(
            trace[first + 1 : last + 1],
            nodes["2"]["pose"],
            nodes["3"]["pose"],
            cloud,
            config["footprint"],
        )
        tr.ramp_region(config, line)
        add("2", "3", "up", line)
    except ValueError as exc:
        issues.append("2-3: " + str(exc))
    if "13" in nodes:
        nodes["13"]["terminal_only"] = True
    data = dict(
        site=site,
        team=team,
        inputs=inputs,
        calibration=calibration,
        nodes=nodes,
        edges=edges,
        issues=issues,
        cell_m=tr.CELL,
        origin=[-6.0, -6.0],
    )
    tr.require(inputs == signature(root, site, team), "输入已变化，请重新生成")
    build = Path(tempfile.mkdtemp(prefix="routes-", dir=folder))
    np.savez_compressed(
        build / "layers.npz",
        trace=trace,
        **{k + "_" + n: v for k, g in grids.items() for n, v in g.items()},
    )
    data["layers_sha256"] = digest(build / "layers.npz")
    (build / "graph.json").write_text(
        json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)
    )
    draw(data, grids, trace, build / "routes.png")
    (build / "alignment.yaml").write_text(yaml.safe_dump(calibration))
    print("候选目录", build, "标定", calibration)
    print("可用点", [k for k, v in nodes.items() if v["available"]])
    print("候选边", [e["id"] for e in edges], *issues, sep="\n")
    return build


def draw(data, grids, trace, out):
    from matplotlib.figure import Figure

    fig = Figure(figsize=(14, 5), layout="constrained")
    for ax, k in zip(fig.subplots(1, 3), tr.LEVELS):
        ax.set_title(k + "   /   field (m)")
        if k not in grids:
            continue
        g = grids[k]
        rgb = np.full((*g["free"].shape, 3), 235, dtype="uint8")
        rgb[~g["legal"]] = [180, 186, 192]
        rgb[g["free"]] = [182, 227, 208]
        rgb[g["solid"]] = [64, 73, 85]
        ax.imshow(rgb.transpose(1, 0, 2), origin="lower", extent=(-6.0125, 6.0125) * 2)
        walked = trace[abs(trace[:, 2] - {"ground": 0, "l1": 0.6, "l2": 0.9}[k]) < 0.07]
        ax.scatter(*walked[:, :2].T, s=4, color="#8a57a9")
        for e in data["edges"]:
            if e["kind"] == "up" and k in ("ground", "l1"):
                ax.plot(*np.array(e["path"]).T[:2], color="#c87910", lw=3)
            elif data["nodes"][e["src"]]["level"] == k:
                ax.plot(*np.array(e["path"]).T[:2], color="#2275bc", lw=1)
        for i, n in data["nodes"].items():
            if n["level"] == k:
                ax.text(
                    *n["pose"][:2],
                    i,
                    ha="center",
                    va="center",
                    color="white",
                    fontsize=8,
                    bbox=dict(
                        boxstyle="circle", fc="#154661" if n["available"] else "#b52b42", ec="none"
                    ),
                )
        limit = {"ground": 5.7, "l1": 3.45, "l2": 1.7}[k]
        ax.set(xlim=(-limit, limit), ylim=(-limit, limit))
    fig.savefig(out, dpi=150)


def load(root, site, team, build):
    folder = root / "maps" / site
    tr.require(build.resolve().parent == folder.resolve(), "候选目录不属于当前场地")
    data = json.loads((build / "graph.json").read_text())
    tr.require(
        data["site"] == site
        and data["team"] == team
        and data["inputs"] == signature(root, site, team)
        and data["layers_sha256"] == digest(build / "layers.npz"),
        "场地、地图、外参或栅格已变化",
    )
    return data


def approved(root, site, team):
    folder = root / "maps" / site
    record = read(folder / ("approved_" + team + ".yaml"))
    build = folder / record["build"]
    data = load(root, site, team, build)
    tr.require(record["sha"] == digest(build / "graph.json"), "路线已变化，需重新核验")
    data["edges"] = [e for e in data["edges"] if e["id"] in record["edges"]]
    return data, build


def main():
    root = Path(os.environ["UP_WS"])
    site, team = os.environ["BR_SITE"], os.environ["BR_TEAM"]
    if sys.argv[1] == "compile":
        tr.require(sys.argv[2:] in ([], ["--manual"]), "仅支持 --manual")
        compile_site(root, site, team, float(os.environ["BR_MAX_ERROR"]), "--manual" in sys.argv)
        return
    folder = root / "maps" / site
    build = folder / input("输入当前场地的候选目录名 routes-... > ").strip()
    data = load(root, site, team, build)
    for e in data["edges"]:
        print(e["id"], e["kind"], round(e["length"], 2), "m")
    selected = input("输入已逐条实测的边，如 1-2 2-3 3-4（平地双向、坡道仅上行）> ").split()
    tr.require(selected and set(selected) <= {e["id"] for e in data["edges"]}, "无效边")
    if input("核对标定、整车净空、坡面、规则与载荷后输入 VERIFIED > ") == "VERIFIED":
        record = dict(build=build.name, sha=digest(build / "graph.json"), edges=selected)
        write_safe(folder / ("approved_" + team + ".yaml"), yaml.safe_dump(record), replace=True)


if __name__ == "__main__":
    main()
