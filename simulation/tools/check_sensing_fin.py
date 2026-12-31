"""Estimate what the hall sensor in STL/soft_fin-sensing.stl reads while the gripper closes on an object.

    python simulation/tools/check_sensing_fin.py    # needs: pip install mujoco numpy trimesh manifold3d rtree scipy networkx

SIMULATION ONLY. It uses the Fin Ray model of paraflex_gripper_test.xml, moves the magnet and the sensor
with the wall segments they sit in, and computes the magnet's field at the sensor. Magnet strength, sensor
sensitivity and fin stiffness are estimates, and the model leaves out the small pocket and recess.
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

import build_models
from check_models import fin_force, fin_geoms, ramp, settle
from fin_ray import load_stl

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import sensing_fin  # noqa: E402

BR = 1.3               # T, ESTIMATE: N42 or so
MV_PER_MT = 9.0        # ESTIMATE: 49E on 3.3 V
FULL_SCALE_MT = 100    # ESTIMATE
# object, lift height [m]: the round one is 20 mm across, the box 30 mm
GRASPS = [("round", -0.165), ("round", -0.175), ("round", -0.185), ("round", -0.2),
          ("box", -0.17), ("box", -0.185), ("box", -0.2)]


def field(centre, axis, point, d=sensing_fin.MAGNET_D, t=sensing_fin.MAGNET_T):
    """Field [mT] of a disc magnet at a point, from the charge on its two faces."""
    u = np.array([0, 0, 1.0]) - axis[2] * axis
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    r, th = np.meshgrid((np.arange(6) + 0.5) / 6 * d / 2, np.arange(24) * np.pi / 12)
    area = r * (d / 12) * (np.pi / 12)
    total = np.zeros(3)
    for s in (1, -1):
        q = centre + s * axis * t / 2 + (r * np.cos(th))[..., None] * u + (r * np.sin(th))[..., None] * v
        k = point - q
        total += s * (area[..., None] * k / np.linalg.norm(k, axis=-1, keepdims=True) ** 3).sum((0, 1))
    return total * BR * 1e3 / (4 * np.pi)


def to_jaw_frame():
    """Rigid transform from STL/soft_fin.stl to the simulation's copy of the same mesh."""
    a = load_stl(sensing_fin.STL / "soft_fin.stl").reshape(-1, 3)
    b = load_stl(build_models.SIM / "assets/paraflex/soft_fin.stl").reshape(-1, 3)
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    R = (u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt).T
    assert abs((a - ca) @ R.T + cb - b).max() < 1e-3, "the two fin meshes differ"
    return R, cb - R @ ca


def segment(joints, x):
    return [name for name, p, _ in joints if p[0] <= x][-1]


def sweep(shape, lift, parts):
    """Close on a fixed object; return rows of (force [N], sensor field [mT])."""
    m = mujoco.MjModel.from_xml_path(str(build_models.SIM / "paraflex_gripper_test.xml"))
    box = m.body("box").id
    m.body_mass[box] *= 20
    m.body_inertia[box] *= 20
    if shape == "round":
        g = m.body_geomadr[box]
        m.geom_type[g], m.geom_size[g] = mujoco.mjtGeom.mjGEOM_CYLINDER, (0.01, 0.02, 0)
        m.geom_quat[g] = (0.5 ** 0.5, 0.5 ** 0.5, 0, 0)
    d = mujoco.MjData(m)
    grip, up = m.actuator("gripper").id, m.actuator("lift").id
    fin, jaw = fin_geoms(m, "left"), m.body("paraflex_left_jaw").id

    def pose(seg):
        b, R = m.body(f"paraflex_left_fin_{seg}").id, d.xmat[jaw].reshape(3, 3)
        return R.T @ (d.xpos[b] - d.xpos[jaw]) * 1e3, R.T @ d.xmat[b].reshape(3, 3)

    mujoco.mj_forward(m, d)
    rest = {p["seg"]: pose(p["seg"]) for p in parts}

    def reading():
        moved = []
        for p in parts:
            (o0, R0), (o1, R1) = rest[p["seg"]], pose(p["seg"])
            moved.append((o1 + R1 @ R0.T @ (p["pos"] - o0), R1 @ R0.T @ p["axis"]))
        (magnet, axis), (element, normal) = moved
        return field(magnet, axis, element) @ normal

    rows = [(0.0, reading())]
    d.ctrl[grip] = opened = m.actuator_ctrlrange[grip][1]
    settle(m, d, 0.3)
    ramp(m, d, up, lift, 0.2)
    settle(m, d, 0.3)
    for pct in range(100, -1, -4):
        d.ctrl[grip] = opened * pct / 100
        settle(m, d, 0.4)
        f = fin_force(m, d, fin, box)
        if f > 0.05:
            rows.append((f, reading()))
    return np.array(rows)


def main():
    b = sensing_fin.build()
    R, t = to_jaw_frame()
    lay, _ = build_models.fin_model()
    parts = []
    for pos, axis, joints in ((b["magnet"].centroid, [0, 1, 0], lay.front_joints),
                              (b["element"], b["normal"], lay.back_joints)):
        p = R @ pos + t
        parts.append(dict(pos=p, axis=R @ np.array(axis, float), seg=segment(joints, p[0])))
    print("magnet in", parts[0]["seg"], "sensor in", parts[1]["seg"],
          f"distance {np.linalg.norm(parts[0]['pos'] - parts[1]['pos']):.1f} mm")
    everything = []
    for shape, lift in GRASPS:
        rows = sweep(shape, lift, parts)
        f, db = rows[:, 0], rows[:, 1] - rows[0, 1]
        everything.append(np.c_[f, db])
        print(f"{shape:5s} {lift:6.3f}  max {f.max():.1f} N, field {rows[0, 1]:.1f} -> {rows[-1, 1]:.1f} mT, "
              + "  ".join(f"{x:.0f} N: {np.interp(x, f, db) * MV_PER_MT:.0f} mV" for x in (1, 2, 3, 4)))
        assert abs(rows[:, 1]).max() < FULL_SCALE_MT, "the sensor would saturate"
        order = np.argsort(f)
        assert (np.diff(abs(db[order])) > -0.3).all(), "the reading does not grow with the force"
    f, db = np.concatenate(everything).T
    k, c = np.polyfit(f, db, 1)
    print(f"all grasps: {abs(k):.2f} mT/N = {abs(k) * MV_PER_MT:.0f} mV/N, "
          f"spread {np.std(db - k * f - c) / abs(k):.2f} N (one sigma), correlation {abs(np.corrcoef(f, db)[0, 1]):.3f}")


if __name__ == "__main__":
    main()
