# Vision mode

`--objects vision` finds objects with the robot's cameras and an object detector instead of the simulator's ground truth. The default, `--objects truth`, is unchanged. Vision mode has run in the simulator only (Isaac, G1-D with Dex1 grippers), on both backends.

```sh
./target/release/efferent run --launcher http://127.0.0.1:18090 --objects vision \
    --detector-cmd "python3 tools/detector/owlv2.py" \
    --example tangerine=tangerine.jpg
```

`tangerine.jpg` is a picture of the object to look for (see [below](#the-detector)); none is shipped.

## How it works

**`find` only looks.** In vision mode `find` takes one frame from the head stereo camera, detects the object in the left eye, matches it in the right eye and triangulates. It never moves the robot. If the object is hidden (the grippers cover the near produce at the home pose) or not detected, it says so: "… is not visible from the head camera (an arm may be in the way)".

**The pick plan does all the moving.** A vision pick is planned in three parts, and each part is checked as a whole before any of it is sent:

1. If an arm is in front of the head camera, move it out of view (`clear`). Take a head frame (`look`) and locate the object: a coarse position, 7–15 mm off in our measurements.
2. Open the gripper, go back through the home pose (`ready`; straight from the clear pose the hand pushed the basket along the counter), and move to two points 2 cm above the pregrasp point, 3 cm apart (`view_a`, `view_b`). Take a wrist camera frame at each and intersect the rays through the detected box centres: the refined position.
3. Approach, grasp 10 mm above the refined position, close, lift. The wrist estimate sat 2–9 mm low in our measurements; a grasp that low stalls on the basket, one 10 mm high still holds the fruit (see [Measured](#measured)).

The plan carries what to do after each `locate` step. When the position comes back, the runner makes the rest of the plan from it and checks the whole new batch (workspace bounds, orientations, contact marks, step order) before sending anything; a failed check fails the pick with nothing moved. The wrist estimate must also lie within 30 mm of the head estimate, otherwise the pick fails ("not trusted"). The session log and `status` show the replanned steps, with the head and wrist estimates.

**Contact on the final descent.** The `grasp` step of a vision pick is marked `contact_ok_mm: 15`. If the backend reports that the arm stalled (launcher) or did not settle (DDS) on that step, and the gripper is within 15 mm of its target, the step counts as reached and the gripper closes. On any other step, or further than 15 mm away, a stall fails the pick as before. Only plan steps carry the mark; there is no general rule in the runner. Truth-mode plans have no marked step.

**Two-view refinement must agree.** The wrist rays must pass within 5 mm of each other, or the pick fails ("the views disagree"). This guards against matching two different objects.

## Camera geometry

Each frame comes with each view's geometry: intrinsics, lens distortion (OpenCV's pinhole model, radial-tangential, with the rational terms k4–k6) and the optical frame in the robot base frame.

**Launcher backend**, and the DDS backend without `--camera-calib`: frame and geometry come from the launcher's `get_camera_image(info=true)`. The launcher computes the geometry from the robot's calibration file and the URDF at the joint state it reads around the frame, and flags a frame during which the camera moved more than 2 mm.

**DDS backend with `--camera teleimager:<host> --camera-calib <file>`**: nothing comes from the launcher. The frame comes from teleimager over ZMQ ([docs/dds.md](dds.md#camera)); the geometry is computed by the runtime:

- Intrinsics and distortion from the calibration file (uniclib format, as Unitree's calibration writes it).
- Mounts from the same file: the head pair from `handeye.head` (left eye on its `parent_link`, right eye by the stereo extrinsic), each wrist camera from `handeye.<side>_arm` (`T_wrist_cam` on its `reference_link`).
- Where those links are: forward kinematics of the URDF at the joint values on `rt/lowstate` (lift, waist, arms), the driver's own state.

The simulator's G1-D does not use its own file's wrist hand-eye (calibrated on a URDF without the Dex1 grippers). It mounts the R1-D's wrist cameras on the Dex1 base link instead: the same gripper. `--wrist-calib <R1-D file> --wrist-calib-urdf <R1-D URDF>` does the same: the R1-D hand-eye is carried to `<side>_dex1_base_link` by the R1-D URDF's fixed joints, and keeps the G1-D's wrist intrinsics. With the simulator's files:

```sh
S=/path/to/unitree_sim_isaaclab
./target/release/efferent run --robot dds --urdf $S/assets/urdf/g1_d_description/g1_d_with_dex1_1.urdf \
    --camera teleimager:127.0.0.1 --camera-calib $S/calib/uniclib_calibration_g1_d.json \
    --wrist-calib $S/calib/uniclib_calibration_r1_d.json \
    --wrist-calib-urdf $S/assets/urdf/r1_d_description/r1_d_with_dex1_1.urdf \
    --objects vision --detector-cmd "python3 tools/detector/owlv2.py" --example tangerine=tangerine.jpg
```

Checked against the launcher: at four arm poses (home, both grippers pitched down 70°, two others), the camera poses computed this way matched the launcher's within 0.36 mm and 0.10° for all four views (test `camera_poses_match_the_launcher`, data in `src/dds/testdata/launcher_cameras.json`; it runs when `EFFERENT_SIM_ROOT` points at `unitree_sim_isaaclab`). The rest is the joint noise between the launcher's two reads.

**Frame and joints at the same instant.** The runtime reads the joint state just before it asks teleimager for a frame and again when the frame has arrived, and computes the views at both. If any optical centre moved more than 2 mm or any optical axis turned more than 0.3° in between, the frame is refused ("the camera moved while the frame was taken"); otherwise it carries the views of the second read. The pick plan takes its frames with the arm settled (`look`, `snap_a`, `snap_b` follow a finished motion). In the DDS runs below the camera moved at most 0.2 mm and 0.03° between the two reads, which were at most 30 ms of robot time apart. Every check is written to the driver's trace (`snap`).

**No fallback.** With `--camera-calib`, a frame or geometry that cannot be had is an error; the runtime does not ask the launcher instead, so a run never mixes the two sources. Without `--camera-calib` everything is as before (launcher), which also needs no calibration files.

The wrist lenses of the G1-D file have a strong radial polynomial that folds back near the image corners. The simulator renders them with a rational fit of it (`monotonic_radial_fit` in its `camera_calibration.py`); the runtime uses the polynomial of the file. Within 300 px of the image centre the two differ by under 0.01° of viewing direction; the objects a pick looks at are near the centre. The launcher reports the fitted terms (k4, k5); they are now read (they were dropped before this change, which put a left wrist ray about 0.4 px off at 50 px from the image centre and 3.5 px off at 100 px).

The geometry code is pure Rust and outside any feature: projection, undistortion (fixed-point iteration as OpenCV's `undistortPoints`), least-squares ray intersection, normalised cross-correlation with subpixel refinement, and the parser for the calibration file.

JPEG frames are decoded with [zune-jpeg](https://crates.io/crates/zune-jpeg) (MIT/Apache-2.0/Zlib). It is pure Rust, a decoder only, and adds two crates (`zune-jpeg`, `zune-core`). The `image` crate would bring encoders and formats the runtime does not use; libjpeg bindings would need a C toolchain.

## The detector

The detector runs as a separate process so the model can live in Python (or later in-process, behind the same `Detector` trait). `--detector-cmd` is run with `sh -c`; it talks JSON lines on stdin and stdout and never opens a port.

| | |
|---|---|
| ready | the process prints `{"ready": true}` once loaded; the runtime waits up to 300 s |
| request | `{"id": 7, "rgb": <raw RGB, base64>, "width": w, "height": h, "text": ["apple"]}` or `… "example": <JPEG, base64>}` |
| answer | `{"id": 7, "boxes": [{"label": "apple", "score": 0.69, "box": [x1, y1, x2, y2]}]}` (pixels) or `{"id": 7, "error": "…"}`; `"id": null` if the request line could not be read |

One request at a time. A pick stopped while it waits for the detector does not wait for the answer: the request is dropped, and its answer, when it comes, is recognised by its id and skipped (a request dropped half written is ended with a newline first; the error it gets back is skipped too). An answer that takes longer than 30 s fails the step, and the process is killed and never asked again. A process that exits, answers with an `error`, or sends a line that is not the awaited answer also fails the step with that message. Text queries need a score of 0.5, example queries 0.9.

`tools/detector/owlv2.py` is the detector we use: OWLv2 ([google/owlv2-base-patch16-ensemble](https://huggingface.co/google/owlv2-base-patch16-ensemble), Apache-2.0, about 0.6 GB). The weights are downloaded from the Hugging Face hub on first start (or pass `--model <path>`); they are not in this repository. It needs `torch`, `transformers` and `pillow`; we ran it with torch 2.11, transformers 5.10.4, tokenizers 0.22.2 and Pillow 12.3 on one GPU. Options: `--model`, `--device`, `--threshold` (0.1).

`--example <object>=<image.jpg>` makes the detector look for things that look like the picture instead of the name. The simulator's "tangerine" is a peeled one; OWLv2 does not find it by name, but it does find it from a crop of a camera frame.

## Measured

All in Isaac Sim (Unitree G1-D with Dex1 grippers, produce counter after `reset_sim object`), launcher backend, OWLv2 on one RTX 5090, one scene layout. Each pick starts from the home pose with fresh objects; it counts when the simulator's ground truth shows the fruit lifted more than 5 cm.

| Object | `--objects truth` | `--objects vision` | Vision pick time |
|---|---|---|---|
| apple (`"apple"`) | 5/5 | 5/5 | 50–52 s |
| tangerine (example image) | 5/5 | 5/5 | 50–51 s |

Pick time is wall clock from plan to lift, without starting the detector (about 5 s, once per process). Truth-mode picks took 30–32 s; vision adds moving the arms out of view and back, three frames, two detector calls and the two viewing motions. The simulator ran at about a third of real time.

Wrist estimate minus the true centre (bottom + half height) over the five vision picks, in mm (x forward, y left, z up):

| Object | mean (x, y, z) | largest \|error\| |
|---|---|---|
| apple | (−4.1, −4.9, −1.8) | (4.2, 5.1, 2.4) |
| tangerine | (−4.8, −1.1, −7.2) | (5.0, 1.3, 8.8) |

The two wrist rays met within 0.3 mm in our checks. The head estimate was 7–15 mm off, mostly low, in an earlier check of two apples and two tangerines.

The grasp tolerance of the pick, measured by offsetting the ground-truth grasp point: z is the tight direction (apple about −5 to +15 mm, tangerine 0 to +10 mm); y is loose (±15–20 mm), x allows about −20 to +10 mm. Hence the 10 mm rise of the grasp point.

Two failures came up on the way and are fixed: straight from the clear pose the right hand pushed the tangerine basket 2–4 cm along the counter before the wrist pictures (0/5 tangerines), and a lift 10 mm higher ran the wrist into a joint limit.

**The redirect demo in vision mode** (`examples/demo-vision.json`: the same two lines as `demo.json`, the correction spoken 1.5 s into `view_a`, as there is no `pregrasp` step in a vision pick), one run with DeepSeek V4.1 Flash and `--no-approval`: hold was confirmed 3 ms after the correction arrived, the model answered in 1.46 s, and the right arm located and picked the tangerine (wrist estimate minus true centre (−4.9, −0.9, −5.9) mm; lifted 0.111 m). The apple stayed in place.

### DDS backend

On 2026-12-17, same simulator and scene (instance at about 0.3× real time), DDS backend with teleimager frames and the geometry from the calibration file as above (`--camera-calib`, R1-D wrist hand-eye), OWLv2 on the simulator instance's own GPU. Picks with `examples/dds_pick.rs` (no model), each from the launcher's home pose with fresh objects, judged as above:

| Object | `--objects vision`, DDS backend | Pick time (DDS) | Pick time (launcher backend, above) |
|---|---|---|---|
| apple (`"apple"`) | 3/3 | 117–119 s | 50–52 s |
| tangerine (example image) | 3/3 | 116–118 s | 50–51 s |

Pick time is from the start of the plan to the end of the lift. The DDS backend's motions are slower (its speed limits, [docs/dds.md](dds.md#how-it-moves)); its truth-mode pick took 58 s against the launcher's 30 s.

Wrist estimate minus the true centre over these picks, in mm (x forward, y left, z up):

| Object | mean (x, y, z) | largest \|error\| |
|---|---|---|
| apple | (−4.0, −5.0, −1.6) | (4.0, 5.1, 1.9) |
| tangerine | (−3.6, −0.9, −1.5) | (3.6, 1.0, 1.6) |

Apple x and y are as on the launcher backend. The tangerine sat 1.5 mm low here against 7.2 mm there: the launcher backend's runs had the wrist lens's rational terms dropped (see [Camera geometry](#camera-geometry)), and the right wrist, which picks the tangerine, has the larger ones. One scene layout; not separated further.

The redirect demo (`examples/demo-vision.json`, DeepSeek V4.1 Flash, `--no-approval`), one run on the DDS backend with the same options: hold was confirmed 4 ms after the correction arrived (the arm still 3 ms after the cancel), the model answered in 1.08 s, and the right arm located and picked the tangerine (wrist estimate minus true centre (−3.6, −0.8, −1.1) mm; lifted 0.112 m). The apple stayed in place. Closing the gripper on the tangerine took 33 s in this run against about 5 s in the picks above; not investigated.

## Limits

- Simulator only. Not run on a real robot or real camera frames.
- The tangerine needs an example image; we cut ours from a wrist camera frame of the simulator.
- The head estimate sits low by up to about 15 mm; the wrist views carry the pick. A pick fails rather than guess when the two disagree by more than 30 mm.
- The DDS backend computes the geometry itself only with teleimager frames and `--camera-calib`; otherwise it asks the launcher. The simulator's G1-D needs the R1-D's wrist hand-eye and URDF (`--wrist-calib`, `--wrist-calib-urdf`), as the simulator itself does.
- The calibration file's joint offsets (`joint_offsets_rad`, real-robot encoder zeros) are not applied; the simulator's joints have none.
- No collision avoidance, as in truth mode.
