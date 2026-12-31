# soft_fin-sensing.stl: change notice

This file is a modified version of upstream work, distributed under the
Apache License 2.0 (section 4(b)). The changes were made by the ParaFlex
Gripper contributors.

## Sources

| Project | Upstream file | Revision | License |
|---|---|---|---|
| XLeRobot | [`hardware/SO101_soft_fin.stl`](https://github.com/Vector-Wangel/XLeRobot/blob/b017b5e6354bd9f61f4247a920c72622ca0aade0/hardware/SO101_soft_fin.stl) | `b017b5e6354bd9f61f4247a920c72622ca0aade0` | [Apache-2.0](https://github.com/Vector-Wangel/XLeRobot/blob/b017b5e6354bd9f61f4247a920c72622ca0aade0/LICENSE) |

## Modifications

- Removed the original body and finger holder, leaving only the soft fin
  ([`soft_fin.stl`](soft_fin.stl)).
- Added a pocket for a 6 × 3 mm disc magnet behind the gripping face.
- Added a recess for a TO-92 hall sensor in the outside of the back wall.

## Tools

`soft_fin.stl` was edited in Blender 5.2; the pocket and the recess are added
by [`tools/sensing_fin.py`](../tools/sensing_fin.py). Units: millimetres.
