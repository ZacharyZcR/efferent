# Unitree G1-D Drawer Pack (`--pack g1d-drawer`)

`src/pack/g1d_drawer/` adds a dual-arm articulated manipulation task pack for the Unitree G1-D with Dex1 parallel grippers: **open a sliding drawer, pick up a 5 cm red block, place it inside the open drawer cavity, and close the drawer**, with preemption, confirmed hold, resume and strict pre-motion safety invariants at every step.

> **Verification status:** Verified **only** in Efferent's built-in deterministic simulator (`SimScene::g1d_drawer()`, `--robot sim`) and deterministic unit/session tests. It has **not** yet been executed live against Isaac Sim GPU physics or physical Unitree G1-D hardware.

---

## 1. Alignment with the Unitree Isaac Lab Task

The pack and its built-in scene preset are derived from inspecting the upstream `unitree_sim_isaaclab` task definition **`Isaac-Pick-Redblock-Into-Drawer-G1D-Dex1-Joint`** (the G1-D wheeled-base Dex1 counterpart to `Isaac-Pick-Redblock-Into-Drawer-G129-Dex1-Joint`):

| Element | Upstream `Isaac-Pick-Redblock-Into-Drawer-G1D-Dex1-Joint` | Built-in `SimScene::g1d_drawer()` (robot base frame) |
| --- | --- | --- |
| **Robot** | Unitree G1-D: wheeled mobile base, two-stage prismatic lift (`LZ_mt_Joint`, `LZ_it_Joint`, `0..0.21 m` each), waist yaw/pitch, dual 7-DoF arms, Dex1 parallel grippers (`0..0.041 m` per finger / `0.082 m` full opening), head stereo + wrist cameras | Dual-arm kinematic G1-D model with Dex1 rate-limited grippers (`0.082 m` full width), rest poses `[0.42, ±0.15, 0.87]`, `WORKSPACE = x [0.20, 0.70]`, `y [-0.45, 0.45]`, `z [0.62, 1.10]` |
| **Base orientation** | Robot spawns facing `-y` toward the cabinet (`pos = (-2.5, -3.52, 0.1114)`), so robot base `+x` points into the cabinet and `+y` points left | Robot base frame (`+x` forward toward cabinet, `+y` left, `+z` up) |
| **Target object** | `Red_block`: `0.05 × 0.05 × 0.05 m` red cuboid (`half_height = 0.025 m`, `mass = 3.0 kg`), spawned near `(-2.5, -4.15, 0.84)` with reset randomization | `red_block`: bottom origin `[0.46, -0.15, 0.73]`, `half_height_m = 0.025 m` (reachable by the right arm) |
| **Articulated cabinet** | `Cabinet` articulation (`cabinet_collider.usd`, based on Sektion cabinet) with `drawer_bottom_joint` (init `0.0`), `drawer_top_joint` (init `0.15`), `door_left_joint`, `door_right_joint`; handle reference frame `drawer_handle_bottom` offset `(0.305, 0.0, 0.01)` from the cabinet root | `drawer_bottom`: closed handle at `[0.54, 0.12, 0.72]`, slides toward the robot along `-x` up to `max_open_m = 0.22 m` (default pull target `0.18 m`), interior cavity centre `0.10 m` behind the handle at `z = 0.70 m` (`half_xy = [0.08, 0.09]`) |

### Backend Requirements

The CLI currently restricts `--pack g1d-drawer` to `--robot sim` only: `launcher`, `dds` and `ext` are rejected before connecting to any driver because no other backend exposes drawer state yet.

`G1dDrawer::check_driver` requires:
- **Commands:** `move_ee`, `grip`
- **Observations:** `state`, `find`

`SimScene::g1d_drawer()` reports `state["drawer"]` (`name`, `open_m`, `max_open_m`, `handle_pos`, `interior_pos`, `interior_half_xy`, `gripped_by`) and `state["grippers"]` (`width_m`, `holding`, `holding_object`) in addition to the standard G1-D arm poses. Scenes without a drawer (including `SimScene::supermarket()`) omit both fields. Backends missing `state["drawer"]` fail closed before any motion starts.

---

## 2. Tool Surface

Core automatically appends `resume`, `hold`, `say` and `recover` to the pack's tools:

| Tool | Kind | Behaviour |
| --- | --- | --- |
| `scene` | Read | Returns current `red_block` pose and `in_drawer` flag, drawer handle/interior positions, `drawer_open_m`, `ready_for_place`, and both arms' poses and gripper holding states. |
| `open_drawer` | Motion | Multi-step preemptible plan (`open` → `pregrasp` → `grasp` → `close` → `pull` → `release` → `retreat`) pulling the handle to `target_open_m` (default `0.18 m`, bounded by `max_open_m`). |
| `pick` | Motion | Multi-step preemptible plan (`open` → `pregrasp` → `approach` → `grasp` → `close` → `lift`) for `red_block` (or a named lowercase object), defaulting to the same-side arm. |
| `place_in_drawer` | Motion | Multi-step preemptible plan (`lift` → `carry` → `lower` → `release` → `retreat`) placing the held object into the open drawer cavity. |
| `close_drawer` | Motion | Multi-step preemptible plan (`open` → `pregrasp` → `grasp` → `close` → `push` → `release` → `retreat`) pushing the drawer back to `open_m = 0.0`. |
| `home` | Motion | Moves one arm (`left` or `right`) back to its rest pose `[0.42, ±0.15, 0.87]` without changing gripper state. |

---

## 3. Safety Invariants

Every motion plan is validated as a whole before any command is sent to the driver:

1. **Workspace & quaternion bounds:** Every `move_ee` step is checked against `WORKSPACE` (`x ∈ [0.20, 0.70]`, `y ∈ [-0.45, 0.45]`, `z ∈ [0.62, 1.10]`) and unit quaternion norm (`|‖q‖ - 1| < 0.02`).
2. **No placement into a closed drawer:** `place_in_drawer` refuses without sending any command whenever `drawer_open_m < 0.14 m` (`MIN_OPEN_FOR_PLACE_M`) or no arm is holding an object, preventing collision with the closed drawer front panel.
3. **No closing while holding an object or blocking the rail:** `close_drawer` refuses with zero motion if either arm holds an object, if `red_block` is airborne or obstructing the drawer front, or if the drawer is already closed within `0.005 m` (travel-limit protection).
4. **No dual-arm mechanism conflict:** `open_drawer`, `place_in_drawer` and `close_drawer` refuse if the other arm is already gripping the drawer handle.
5. **Preemption & confirmed hold at every step:** Every motion step is a cancellable `move_ee` or `grip` command. Interrupting mid-`pull` or mid-`carry` cancels the active goal by ID, confirms hold with zero stale commands, and can be safely resumed (`resume`) or redirected (`home` / another skill).

---

## 4. Running Locally (No GPU Required)

Run interactively with the built-in deterministic simulator:

```bash
efferent run --pack g1d-drawer --robot sim --no-approval
```

Run the deterministic unit, safety-refusal, interruption and session integration tests:

```bash
cargo test pack::g1d_drawer
cargo test sim::tests::drawer_scene
```
