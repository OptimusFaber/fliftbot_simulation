# BS v21 — winding machine and clear exit

Standalone Gazebo map based on `BS_v21_Gazebo_winder_and_exit.zip` and its
`world_lidar.sdf`. It preserves the V21 warehouse geometry, six pens, added
scaled winding machine and cleared northwest exit. The 84 reference marker
poses and IDs are aligned to the current `bs` world; marker meshes and textures
are resolved from the shared local `bs_new_metric_assets` and `bs_new_assets`
model packages.

Run with `./sim.sh up bs_v21 pandar` from the `fliftbot_sim` directory.

Structural previews: [southwest](previews/01_overview_southwest.png),
[northeast](previews/02_overview_northeast.png), and [northwest exit](previews/11_northwest_exit_clear.png).

## Validation notes

- 98 top-level models, 84 reference markers, 763 collision elements.
- The source V21 QA reports 0 invalid poses and no overlap above 0.003 m²
  between the copied winding machine and existing collision boxes.
- The six-pen structure is retained from V21. Its pallet collision boxes are
  within the post-bounded pen bays; no pallet box crosses a pen divider.
- The four northwest wall-stock groups removed in V21 remain removed; its QA
  reports 32 remaining wall groups and no removed structural walls.
- Static checks do not replace a live Gazebo startup or a robot navigation run.
