# YUBI gripper meshes (official model)

The meshes in `left/` and `right/` and the frames in `frames.yaml` are derived
from the YUBI Gripper (DYNAMIXEL) design. YUBI (Yielding Universal Bidigital
Interface) is developed by Frontier Research Center, Toyota Motor Corporation.

- Source Location: https://github.com/Toyota/yubi-hw
- Copyright 2026 Toyota Motor Corporation
- Licence: CERN Open Hardware Licence Version 2 - Weakly Reciprocal
  (CERN-OHL-W-2.0), reproduced in `LICENSE` in this directory. It applies to
  the files of this directory, not to the rest of this package.

They come from the modified YUBI meshes of AIRoA's yubi-real2sim
(https://github.com/airoa-org/yubi-real2sim, commit
`c1d5d416f2d42061e60c32cbb25de5cb6018f804`): `robosuite_env/assets/yubi_left/`,
`yubi_right/` and the MJCF files `yubi_left.xml`, `yubi_right.xml`. That
repository's `THIRD_PARTY_NOTICES` (A.4) gives its own modification notice:
the assembled gripper COLLADA scenes were split into 60 per-part OBJ meshes,
re-exported for MuJoCo and given CoACD convex collision parts (2026-07-05/06),
and 102 convex collision guards per hand were added (2026-08-25).

Modification notice (CERN-OHL-W-2.0 section 3.3(b)). Modified for SOBIT HOME
(`sobit_home_description`) on 2026-11-28, by
`tools/yubi_official_meshes_from_mjcf.py`:

- The visual parts of `visual_mj/` were placed as the MJCF places them,
  grouped per URDF link and colour (`<link>_<colour>.STL`), and decimated per
  part (quadric decimation, about 240k to 74k faces per gripper).
- The collision parts (`coll_mj_hulls/` and `guard_collision/`) were placed
  the same way and merged into fewer convex parts per link
  (`<link>_col_<i>.STL`, 16 palm, 4 camera, 10 per finger), each reduced to
  at most 128 vertices.
- The FR3 mounting parts (`fr3_yubi_right_registered/`) are not used.
- `frames.yaml` holds the link frames, joint range, camera pose, grip site and
  inertias taken from the MJCF files.
