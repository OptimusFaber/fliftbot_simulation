# Model snapshots

- **test-model-1** — liked revision (attached sensor head, active forks, euro_pallet+boxes). Archived before switching to updated zip.
- **test-model-2** — from `Flifltbot description revision 2.zip` (low floor LiDARs, prismatic forks 0–0.8 m, wooden 0.8×1.2×0.15 m pallet with fork tunnels). Active sim uses `models/flifltbot` + `models/pallet`.

To restore test-model-1:
```bash
cp -a models/snapshots/test-model-1/flifltbot models/
cp -a models/snapshots/test-model-1/euro_pallet models/
# point world include back to euro_pallet / prior mission
```
