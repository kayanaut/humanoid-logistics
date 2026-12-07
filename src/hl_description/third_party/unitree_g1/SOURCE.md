# Vendored Unitree G1 description

- Upstream: https://github.com/unitreerobotics/unitree_ros/tree/de7f712acbe0b9dde77ca4e1c35183396c2a9b82/robots/g1_description
- Commit: `de7f712acbe0b9dde77ca4e1c35183396c2a9b82`
- License: BSD-3-Clause (see `LICENSE`, copied unchanged from the upstream repository)
- Files: `g1_29dof_rev_1_0.urdf`, `g1_29dof_rev_1_0.xml` and the 35 meshes the URDF references.
  They are unmodified. `MANIFEST.sha256` lists their checksums.
- Regenerate: `src/hl_description/scripts/fetch_g1_assets.py` (empty this directory first).
- Our changes (collision primitives, sensors, ros2_control, armature) live in
  `urdf/g1_body.xacro`, produced by `scripts/build_body_xacro.py`.
