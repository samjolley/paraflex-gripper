"""Build STL/soft_fin-sensing.stl: the soft fin with a magnet pocket behind the gripping face and a
hall-sensor recess in the back wall.

    python tools/sensing_fin.py        # needs: pip install numpy trimesh manifold3d rtree scipy networkx

A pressed Fin Ray fin shears: the front and back walls slide past each other. The magnet therefore sits
nearly opposite the sensor and moves sideways past it. Positions were picked with
simulation/tools/check_sensing_fin.py. All lengths in mm, in the frame of STL/soft_fin.stl.
"""
from pathlib import Path

import numpy as np
import trimesh

STL = Path(__file__).resolve().parents[1] / "STL"

MAGNET_D, MAGNET_T = 6.0, 3.0
MAGNET_FIT = 0.3                 # ESTIMATE: raise it if the magnet does not slide in
SENSOR = (3.0, 4.1, 1.5)         # ESTIMATE, 49E in TO-92: along the legs, across them, thick
SENSOR_FIT = 0.3
ELEMENT_DEPTH = 0.5              # ESTIMATE: hall element below the sensor's marked face
FACE_Y, FRONT_INNER_Y = 103.52, 102.53   # gripping face and inner side of the front wall
MAGNET_X, SENSOR_X = 72.8, 74.3
BOSS_WALL = 0.9                  # around the magnet
FLOOR = 0.9                      # back wall left between the sensor and the ribs
RECESS_L = 12.0                  # sensor, trimmed legs and solder joints


def box(x, y, z):
    return trimesh.creation.box(bounds=np.array([x, y, z], float).T)


def back_wall(fin, x, z):
    """Outer point, inner point and outward unit normal of the back wall at x."""
    def hits(x):
        y = np.sort(fin.ray.intersects_location([[x, 0, z]], [[0, 1, 0]])[0][:, 1])
        return y[0], y[1]
    (a, _), (b, _) = hits(x - 1), hits(x + 1)
    n = np.array([b - a, -2.0]) / np.hypot(b - a, 2.0)
    outer, inner = hits(x)
    p = np.array([x, outer, z])
    return p, (inner - outer) * abs(n[1]), np.array([*n, 0.0])


def mid_height(fin, x):
    """Half the fin's width (its print height) at x."""
    return fin.section([1, 0, 0], [x, 0, 0]).bounds[1][2] / 2


def build():
    """Return the original fin, the sensing fin, and the seated magnet and sensor."""
    fin = trimesh.load(STL / "soft_fin.stl")
    z = mid_height(fin, MAGNET_X)

    half, deep = (MAGNET_D + MAGNET_FIT) / 2, MAGNET_T + MAGNET_FIT
    boss = box((MAGNET_X - half - BOSS_WALL, MAGNET_X + half + BOSS_WALL),
               (FRONT_INNER_Y - deep - BOSS_WALL, FRONT_INNER_Y + 0.5), (0, 40))
    boss = boss.intersection(fin.convex_hull)
    slot = box((MAGNET_X - half, MAGNET_X + half), (FRONT_INNER_Y - deep, FRONT_INNER_Y),
               (z - MAGNET_D / 2, 40))
    magnet = trimesh.creation.cylinder(MAGNET_D / 2, MAGNET_T)
    magnet.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], [0, 1, 0]))
    magnet.apply_translation([MAGNET_X, FRONT_INNER_Y - deep / 2, z + 0.01])

    p, wall, n = back_wall(fin, SENSOR_X, z)
    root = np.array([-n[1], n[0], 0.0])                  # along the wall, towards the holder
    root *= np.sign(root[0])
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack([root, np.cross(n, root), n])
    if np.linalg.det(frame[:3, :3]) < 0:
        frame[:3, 1] *= -1
    frame[:3, 3] = p - n * (wall - FLOOR)                # origin on the recess floor
    up = np.sign(frame[2, 1])
    w, start, out = (SENSOR[1] + SENSOR_FIT) / 2, -(SENSOR[0] + SENSOR_FIT) / 2, 8.0
    # The recess roof slopes at 45 degrees so that it prints without support.
    section = [(-w * up, 0), (w * up, 0), ((w + out) * up, out), (-w * up, out)]
    recess = trimesh.convex.convex_hull([(x, y, h) for x in (start, start + RECESS_L) for y, h in section])
    recess.apply_transform(frame)
    sensor = trimesh.creation.box(SENSOR)
    sensor.apply_translation([0, 0, SENSOR[2] / 2 + 0.01])
    sensor.apply_transform(frame)

    sensing = trimesh.boolean.union([fin, boss]).difference(trimesh.util.concatenate([slot, recess]))
    element = p - n * (wall - FLOOR - ELEMENT_DEPTH)
    return dict(fin=fin, sensing=sensing, magnet=magnet, sensor=sensor, wall=wall, element=element, normal=n)


def check(b):
    fin, s = b["fin"], b["sensing"]
    assert s.is_watertight and s.body_count == 1, "not one closed solid"
    assert np.allclose(s.bounds, fin.bounds, atol=1e-3), "the outline changed"
    for part in ("magnet", "sensor"):
        assert s.intersection(b[part]).volume < 1e-3, f"the {part} does not fit"
    # The gripping face stays as it was: same area at y = FACE_Y.
    area = [m.area_faces[(abs(m.triangles[:, :, 1] - FACE_Y) < 0.01).all(axis=1)].sum() for m in (fin, s)]
    assert area[0] > 100 and abs(area[0] - area[1]) < 0.01, f"the gripping face changed: {area}"
    for name, m in (("added", s.difference(fin)), ("removed", fin.difference(s))):
        print(f"{name}: {m.volume:.0f} mm^3")
        assert m.difference(box((68, 85), (80, 103), (0, 40))).volume < 0.01, "changed outside the sensor area"
    print(f"magnet centre {b['magnet'].centroid.round(2)}, hall element {b['element'].round(2)}, "
          f"back wall there {b['wall']:.2f}")


if __name__ == "__main__":
    b = build()
    check(b)
    b["sensing"].export(STL / "soft_fin-sensing.stl")
