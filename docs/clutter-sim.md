# Seeded tabletop clutter

All nine MuJoCo drivers and the [Isaac Sim driver](isaac-universal-sim.md)
accept `--clutter none|light|dense` and share `--seed`
(default `0`) with [perturbations](perturb-sim.md). Simulation only. The default
`none` leaves the scene and greeting unchanged.

```sh
python3 tools/drivers/mujoco_driver.py --scene universal:u1_1_precision_place \
  --clutter dense --seed 7 --physics-log trial.physics.jsonl
```

For [Universal](universal-bench.md), put both flags inside `--driver-cmd`.
The task set, capability checks and scoring rules stay the same.
Isaac Sim and MuJoCo use the same Franka layout for a given Universal task,
tier and seed. Isaac Sim also accepts clutter on its empty `default` bench.
Use `--warmup --clutter dense` to warm the extra materials in Isaac Sim.

- `light` adds one compound shape and one block.
- `dense` adds a mug with a square handle, a capped bottle, a T tool, an L
  bracket, a shallow tray and two blocks.

Each item is one ordinary, non-fragile free body. Boxes and cylinders provide
both visible surfaces and contacts. The renderer shows the solid mug body and
open handle in RGB and depth. The public object size bounds the whole shape.
Contacts on any part count towards the same grip and physics record. The
uncalibrated density is 650 kg/m³ and the nominal sliding friction is 1.

A local random stream uses the task or native scene name, driver profile,
tier and seed. Sampling tries the workspace first, then the clear tabletop.
The layout reserves object and zone footprints, fixture travel, home TCPs and
60 mm on each side of segmented home-to-object and object-to-goal paths.
Strike and sweep lanes include the approach and follow-through. New
footprints must leave at least 15 mm between each other and these reservations. A crowded custom layout can fail placement. These checks cover
initial placement. Moving links, redirected motions and struck objects can
still hit clutter.

With clutter enabled, the greeting includes e.g.
`capabilities.clutter = {"tier":"dense","seed":7}`. The first physics sample
includes `"clutter":"dense","seed":7`. For step-by-step replay, use the same
environment, scene, flags and commands on the same simulation steps.

Keep the physics logs alongside `summary.json` when using
`tools/compare_universal.py`. For a standalone summary, preserve the tier in
its `clutter` field. The tool treats absent metadata as `none`, rejects
conflicting tiers within a run and disables the common intersection across
tiers. Different seeds within a tier remain comparable.
