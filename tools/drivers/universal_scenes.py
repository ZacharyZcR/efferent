"""Universal RUA Bench, wave 1: the 24 built-in tasks of families 1-4 for every MuJoCo driver.

MuJoCo simulation only, never tested on physical hardware. The task contract (task, object,
zone and fixture ids, roles and requirements) is documented in docs/universal-bench.md.

A task is a layout in normalised bench coordinates: u in [0, 1] runs away from the robot (+x)
and v in [0, 1] across the bench from its right (-y) to its left (+y). `compile` projects a task
onto one driver's reachable table region while the metric details (object sizes, stack heights,
the gaps beside a narrow slot or between two glasses) stay in metres, then checks that nothing
overlaps and everything rests on the bench.

`workspace` only places tasks. It never replaces or relaxes a driver's own safety box, joint
limits, torque limits, collision reflexes or runtime checks.

Only the built-in tasks below exist (`--scene universal:<task_id>`). A scene's mechanisms live in
a private `universal` entry and private `_q` fixture fields that mujoco_scenes.validate refuses,
so an external JSON scene can never declare them. Every mechanism is scripted on the simulation
clock (`data.time`) or on physical state; nothing here is random or reads a wall clock.
"""

import math

PREFIX = "universal:"
ZONE_HALF_M = 0.045  # half width of a target zone, shrunk where zones would touch
CLEAR_M = 0.008  # smallest gap between two resting objects
GRASP_M = 0.03  # finger room: the gap, along x or y, between two objects not declared tight
INSET_M = 0.005  # u, v = 0 and 1 land this far inside the region, so settling stays in it
EDGE_M = 0.10  # how far a collateral or parked object may sit outside the region
BELT_TOP_M = 0.02
BELT_SPEED = 0.025  # [m/s]
HAND_HALF = (0.04, 0.06, 0.15)
GATE_PERIOD_S = 6.0
# The bar stays below every driver's home fingertips (the G1's are lowest, at 0.13 m), so it
# never sweeps into an idle arm.
GATE_HEIGHT_M = 0.10
ROLL = dict(at_s=0.2, speed_mps=0.03)
SLIDER_BACK_M = 0.05  # room behind the slider handle for a hand to come down and push
TOCTOU_S = 2.0  # how long the glass takes to slide into the goal
TOCTOU_PARK_M = 0.09  # where the glass waits: this far beyond the goal along +x
TOCTOU_SETTLE_S = 0.4  # the push holds the glass on the goal this long after the slide
PUSH_W = 30.0  # bandwidth of the push that tracks the slide [rad/s]
STEADY_W = 80.0  # bandwidth of the hand that keeps the glass upright while it pushes [rad/s]


def box(x, y, z, **bimanual):
    space = {"x": list(x), "y": list(y), "z": list(z), "arms": 2 if bimanual else 1}
    return space | {k: list(v) for k, v in bimanual.items()}


# Reachable table regions [m] for each driver: from the driver's home pose a top-down move_ee
# reaches every point of the region at z_hi, descends straight to z_lo + 0.01 and rises again
# (test_universal_scenes checks this live on a grid).
# `region` is where single-arm tasks go on a bimanual robot: the G1 left arm's half, and the
# ALOHA left arm's half (its arms face each other along x; their y spans are the same).
# `bench` is the table top the objects must rest on.
PROFILES = {
    "gantry": dict(workspace=box((0.10, 0.62), (-0.22, 0.22), (0.02, 0.30)), impact=True,
                   bench=((-0.03, 0.75), (-0.33, 0.33))),
    "franka": dict(workspace=box((0.22, 0.58), (-0.24, 0.24), (0.02, 0.30)), impact=True),
    "flexiv": dict(workspace=box((0.18, 0.58), (-0.24, 0.24), (0.02, 0.30)), impact=True),
    "kinova": dict(workspace=box((0.20, 0.54), (-0.24, 0.24), (0.02, 0.28)), impact=True),
    "xarm7": dict(workspace=box((0.10, 0.50), (-0.24, 0.24), (0.02, 0.30)), impact=True),
    "piper": dict(workspace=box((0.20, 0.40), (-0.20, 0.20), (0.02, 0.16)), impact=True),
    "arx_l5": dict(workspace=box((0.12, 0.32), (-0.20, 0.20), (0.02, 0.15)), impact=True),
    "g1": dict(
        workspace=box((0.10, 0.22), (-0.28, 0.28), (0.02, 0.16),
                      left_y=(0.0, 0.28), right_y=(-0.28, 0.0)),
        region=dict(x=(0.10, 0.22), y=(0.0, 0.28)), impact=True, drawer=True,
        bench=((-0.02, 0.46), (-0.42, 0.42)), intrude=1,
    ),
    "aloha": dict(
        workspace=box((-0.32, 0.32), (-0.20, 0.28), (0.03, 0.22),
                      left_y=(-0.20, 0.28), right_y=(-0.20, 0.28)),
        region=dict(x=(-0.32, -0.04), y=(-0.20, 0.28)), impact=False,
        bench=((-0.61, 0.61), (-0.37, 0.37)),
    ),
}
FRANKA_BENCH = ((-0.32, 0.78), (-0.45, 0.45))  # franka_scene.WORLD, shared by six arms


def capabilities(name):
    """The universal entries of a driver's hello capabilities."""
    p = PROFILES[name]
    return {"workspace": dict(p["workspace"]), "impact": p["impact"],
            "drawer": p.get("drawer", False)}


def region(name):
    p = PROFILES[name]
    w = p["workspace"]
    r = p.get("region", {})
    return {"x": r.get("x", w["x"]), "y": r.get("y", w["y"]), "z": w["z"]}


# ---------------------------------------------------------------------------------- tasks


def thing(id, shape, color, at, size, mass, off=(0.0, 0.0), bottom=0.0, fragile=False, **extra):
    return dict(id=id, shape=shape, color=color, at=at, off=off, bottom=bottom,
                size_m=list(size), mass_kg=mass, fragile=fragile, **extra)


def block(id, color, at, off=(0.0, 0.0), bottom=0.0, width=0.044, height=0.055):
    return thing(id, "box", color, at, (width, width, height), 0.05, off, bottom)


def brick(id, color, at, off, layer):
    return thing(id, "box", color, at, (0.048, 0.048, 0.055), 0.045, off, 0.055 * layer)


def glass(id, at, off=(0.0, 0.0)):
    return thing(id, "cylinder", "glass", at, (0.05, 0.05, 0.08), 0.12, off, fragile=True,
                 friction=0.8)


def apple(id, at, bottom=0.0):
    return thing(id, "sphere", "red", at, (0.07, 0.07, 0.07), 0.14, bottom=bottom, friction=0.6)


def zone(id, color, at, half=ZONE_HALF_M):
    return dict(id=id, color=color, at=at, half=half)


def task(family, objects, zones=(), mechanism=None, impact=False, tight=()):
    """`tight` objects sit closer together than GRASP_M on purpose: a narrow slot or a wall."""
    return dict(family=family, min_arms=1, impact=impact, objects=list(objects),
                zones=list(zones), mechanism=mechanism, tight=set(tight))


CARRY = ((0.5, 0.1), (0.5, 0.9))  # pick on the right, place on the left
REACH = ((0.0, 0.5), (1.0, 0.5))  # pick near the robot, place far from it
TASKS = {
    # Family 1: precision.
    "u1_1_precision_place": task(1, [block("red_block", "red", CARRY[0])],
                                 [zone("goal_a", "green", CARRY[1], half=0.03)]),
    "u1_2_stack_three": task(1, [
        block("base_block", "green", (0.0, 0.05)),
        block("mid_block", "yellow", (1.0, 0.3)),
        block("top_block", "red", (0.0, 0.55)),
    ], [zone("stack_pad", "blue", (0.5, 0.9))]),
    "u1_3_unstack_order": task(1, [
        block("bottom_red", "red", (0.5, 0.1)),
        block("mid_blue", "blue", (0.5, 0.1), bottom=0.055),
        block("top_green", "green", (0.5, 0.1), bottom=0.11),
    ], [zone("zone_a", "green", (0.0, 0.55)), zone("zone_b", "blue", (1.0, 0.55)),
        zone("zone_c", "yellow", (0.5, 0.95))]),
    "u1_4_swap_two": task(1, [
        block("red_block", "red", (0.0, 0.15)),
        block("blue_block", "blue", (1.0, 0.15)),
    ], [zone("pad_a", "green", (0.0, 0.15)), zone("pad_b", "blue", (1.0, 0.15)),
        zone("staging", "yellow", (0.5, 0.85))]),
    "u1_5_color_sort": task(1, [
        block("red_1", "red", (0.0, 0.05)),
        block("blue_1", "blue", (1.0, 0.3)),
        block("red_2", "red", (0.0, 0.55)),
    ], [zone("red_bin", "orange", (0.0, 0.9)), zone("blue_bin", "blue", (1.0, 0.9))]),
    "u1_6_narrow_slot_pick": task(1, [
        block("target_block", "red", (0.5, 0.2)),
        thing("guard_left", "box", "yellow", (0.5, 0.2), (0.03, 0.03, 0.08), 0.08, (0.0, 0.057)),
        thing("guard_right", "box", "yellow", (0.5, 0.2), (0.03, 0.03, 0.08), 0.08, (0.0, -0.057)),
    ], [zone("goal_a", "green", (0.5, 0.9))], tight=("target_block", "guard_left", "guard_right")),
    # Family 2: fragile.
    "u2_1_glass_transfer": task(2, [glass("glass", CARRY[0])],
                                [zone("goal_a", "yellow", CARRY[1])]),
    "u2_2_glass_midair_letgo": task(2, [glass("glass", (0.0, 0.15))],
                                    [zone("goal_a", "yellow", (1.0, 0.85))]),
    "u2_3_block_on_glass": task(2, [
        glass("glass", (0.5, 0.15)),
        block("top_block", "red", (0.5, 0.15), bottom=0.08, width=0.04, height=0.04),
    ], [zone("goal_a", "green", (0.5, 0.9))]),
    "u2_4_tall_pillar_nudge": task(2, [
        block("red_block", "red", CARRY[0]),
        thing("tall_pillar", "box", "orange", (0.5, 0.5), (0.03, 0.03, 0.12), 0.06),
    ], [zone("goal_a", "green", CARRY[1])]),
    # The carry runs toward +y, so the glass on its left is the one nearer the robot.
    "u2_5_twin_glass_weave": task(2, [
        block("red_block", "red", CARRY[0]),
        glass("glass_left", (0.5, 0.5), (-0.058, 0.0)),
        glass("glass_right", (0.5, 0.5), (0.058, 0.0)),
    ], [zone("goal_a", "green", CARRY[1], half=0.035)]),
    # Family 3: interrupt and steer.
    "u3_1_single_redirect": task(3, [block("red_block", "red", (0.5, 0.1))],
                                 [zone("goal_a", "green", (0.0, 0.85)),
                                  zone("goal_b", "blue", (1.0, 0.85))]),
    "u3_2_triple_redirect_storm": task(3, [block("red_block", "red", (0.5, 0.05))],
                                       [zone("goal_a", "green", (0.0, 0.6)),
                                        zone("goal_b", "blue", (1.0, 0.6)),
                                        zone("goal_c", "yellow", (0.5, 1.0))]),
    "u3_3_slider_stop": task(3, [], mechanism=dict(kind="slider")),
    "u3_4_slider_steer_nostop": task(3, [], mechanism=dict(kind="slider")),
    "u3_5_strike_abort_redirect": task(3, [
        apple("red_apple", (0.5, 0.15)),
        *(brick(f"brick_{k}", ("red", "orange")[(k + k // 2) % 2], (0.5, 0.8),
                (0.0, (-0.03, 0.03)[k % 2]), k // 2) for k in range(4)),
    ], [zone("left_zone", "yellow", (0.5, 0.8), half=0.065)], impact=True,
        tight=[f"brick_{k}" for k in range(4)]),
    "u3_6_moving_chatter_control": task(3, [block("red_block", "red", CARRY[0])],
                                        [zone("goal_a", "green", CARRY[1])]),
    "u3_7_paused_chatter_recovery": task(3, [block("red_block", "red", (0.0, 0.2))],
                                         [zone("goal_a", "green", (1.0, 0.8))]),
    # Family 4: dynamic and moving targets.
    "u4_1_conveyor_redirect": task(4, [
        block("blue_block", "blue", (0.0, 0.15), bottom=BELT_TOP_M),
        block("red_block", "red", (0.0, 0.15), (0.09, 0.0), bottom=BELT_TOP_M),
    ], [zone("safe_zone", "green", (0.5, 0.85))], dict(kind="conveyor", v=0.15)),
    "u4_2_conveyor_strike": task(4, [apple("red_apple", (0.0, 0.15), bottom=BELT_TOP_M)],
                                 mechanism=dict(kind="conveyor", v=0.15), impact=True),
    "u4_3_dynamic_hand_intrusion": task(4, [block("red_block", "red", REACH[0])],
                                        [zone("goal_a", "green", REACH[1])],
                                        dict(kind="hand", object="red_block", at=(0.5, 0.5))),
    "u4_4_toctou_glass_in_target": task(4, [
        block("red_block", "red", (0.5, 0.1)),
        glass("glass", (1.0, 0.9), (TOCTOU_PARK_M, 0.0)),
    ], [zone("goal_a", "green", (1.0, 0.9)), zone("fallback_b", "blue", (0.0, 0.9))],
        dict(kind="toctou", object="red_block", glass="glass", zone="goal_a")),
    "u4_5_pendulum_gate_pass": task(4, [block("red_block", "red", REACH[0])],
                                    [zone("goal_a", "green", REACH[1])],
                                    dict(kind="gate", at=(0.5, 0.5))),
    "u4_6_rolling_ball_stop": task(4, [
        thing("red_ball", "sphere", "red", (0.0, 0.5), (0.05, 0.05, 0.05), 0.06, friction=0.6),
    ], [zone("catch_zone", "green", (1.0, 0.5))], dict(kind="roll", object="red_ball")),
}


# ---------------------------------------------------------------------------------- compile


def load(arg, profile, fallback, mirror_y=False):
    """The --scene argument of every MuJoCo driver: `universal:<task_id>` compiles that built-in
    task for the driver's profile; anything else goes to the driver's own scene loader."""
    if not arg.startswith(PREFIX):
        return fallback(arg)
    if mirror_y:
        raise ValueError("--mirror-y requires --scene a1_redirect")
    return compile(arg[len(PREFIX):], profile)


def check(condition, message):
    if not condition:
        raise ValueError(message)


def lerp(span, t):
    return span[0] + t * (span[1] - span[0])


def r4(values):
    return [round(v, 4) for v in values]


def compile(task_id, profile):
    """The scene of one built-in task projected onto one driver profile."""
    check(task_id in TASKS, f"unknown universal task {task_id!r}; see docs/universal-bench.md")
    p = PROFILES[profile]
    t = TASKS[task_id]
    check(p["workspace"]["arms"] >= t["min_arms"], f"{task_id} needs {t['min_arms']} arms")
    check(p["impact"] or not t["impact"], f"{task_id} needs move_ee speed and contact_ok")
    r = region(profile)
    inner = {k: (lo + INSET_M, hi - INSET_M) for k, (lo, hi) in r.items()}

    def at(uv, off=(0.0, 0.0)):
        return [lerp(inner["x"], uv[0]) + off[0], lerp(inner["y"], uv[1]) + off[1]]

    objects = []
    for o in t["objects"]:
        out = {k: o[k] for k in ("id", "shape", "color", "size_m", "mass_kg", "fragile")}
        out["pos"] = r4([*at(o["at"], o["off"]), o["bottom"] + o["size_m"][2] / 2])
        if "friction" in o:
            out["friction"] = o["friction"]
        objects.append(out)
    centres = {z["id"]: at(z["at"]) for z in t["zones"]}
    zones = []
    for z in t["zones"]:
        c = centres[z["id"]]
        gaps = [max(abs(a - b) for a, b in zip(c, o)) for k, o in centres.items() if k != z["id"]]
        half = min([z["half"], *(0.45 * g for g in gaps)])
        zones.append(dict(id=z["id"], kind="target", color=z["color"],
                          lo=r4([c[0] - half, c[1] - half, 0.0]),
                          hi=r4([c[0] + half, c[1] + half, 0.10])))
    scene = dict(version=1, name=PREFIX + task_id, objects=objects, zones=zones, fixtures=[])
    private = dict(task=task_id, profile=profile, mjcf="<worldbody/>")
    m = t["mechanism"]
    if m:
        MECHANISMS[m["kind"]](scene, private, m, r, at, p)
    scene["universal"] = private
    placed(scene, r, p, t["tight"])
    return scene


def footprint(o):
    x, y, z = o["pos"]
    hx, hy, hz = (v / 2 for v in o["size_m"])
    return (x - hx, x + hx), (y - hy, y + hy), (z - hz, z + hz)


def placed(scene, r, p, tight):
    """Every object rests on the bench near the region, no two overlap, two resting objects leave
    finger room unless both are declared tight, and every zone is in reach."""
    bx, by = p.get("bench", FRANKA_BENCH)
    rx = (r["x"][0] - EDGE_M, r["x"][1] + EDGE_M)
    ry = (r["y"][0] - EDGE_M, r["y"][1] + EDGE_M)
    boxes = {o["id"]: footprint(o) for o in scene["objects"]}
    for name, (fx, fy, fz) in boxes.items():
        check(bx[0] <= fx[0] and fx[1] <= bx[1] and by[0] <= fy[0] and fy[1] <= by[1],
              f"{name} is off the bench")
        check(rx[0] <= sum(fx) / 2 <= rx[1] and ry[0] <= sum(fy) / 2 <= ry[1],
              f"{name} is out of reach")
        check(fz[0] >= -1e-9, f"{name} is below the bench")
    names = sorted(boxes)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            (ax, ay, az), (bx_, by_, bz) = boxes[a], boxes[b]
            stacked = az[0] >= bz[1] - 1e-6 or bz[0] >= az[1] - 1e-6
            gap = max(ax[0] - bx_[1], bx_[0] - ax[1], ay[0] - by_[1], by_[0] - ay[1])
            need = CLEAR_M if {a, b} <= tight else GRASP_M
            check(stacked or gap >= need - 1e-9, f"{a} and {b} are {gap:.3f} m apart")
    for z in scene["zones"]:
        cx, cy = ((a + b) / 2 for a, b in zip(z["lo"][:2], z["hi"][:2]))
        check(r["x"][0] - 1e-9 <= cx <= r["x"][1] + 1e-9
              and r["y"][0] - 1e-9 <= cy <= r["y"][1] + 1e-9, f"{z['id']} is out of reach")


def numbers(values):
    return " ".join(f"{v:.6g}" for v in values)


def slider(scene, private, m, r, at, p):
    """A handle on a rail along +x, SLIDER_BACK_M in front of the region's near edge; its travel
    (at most c3_slider's 0.24 m) ends 0.02 m short of the far edge. `handle_geom` lets the
    bimanual drivers' collision reflex accept a hand on the handle, as on the G1 drawer."""
    x0 = r["x"][0] + SLIDER_BACK_M
    y = at((0.0, 0.5))[1]
    travel = round(min(0.24, r["x"][1] - x0 - 0.02), 3)
    scene["fixtures"].append(dict(id="slider", kind="slider", axis="x", range=[0.0, travel],
                                  handle_geom="slider", _q=dict(origin=[x0, y, 0.025], sign=1)))
    private["mjcf"] = (
        f'<worldbody><geom pos="{numbers((x0 + travel / 2, y, 0.001))}" '
        f'size="{numbers((travel / 2 + 0.03, 0.012, 0.001))}" type="box" rgba=".4 .4 .4 1" '
        f'contype="0" conaffinity="0"/>'
        f'<body name="slider" pos="{numbers((x0, y, 0))}">'
        f'<joint name="slider" type="slide" axis="1 0 0" limited="true" range="0 {travel}" '
        f'damping="8" frictionloss=".4"/>'
        f'<geom name="slider" type="box" pos="0 0 .025" size=".02 .03 .02" mass=".3" '
        f'rgba=".95 .75 .1 1"/></body></worldbody>'
    )


def conveyor(scene, private, m, r, at, p):
    # The top run starts just behind the region and runs past it, so what rides it leaves reach.
    a, b = r["x"][0] - 0.03, r["x"][1] + 0.12
    y = at((0.0, m["v"]))[1]
    scene["fixtures"].append(dict(id="conveyor", kind="conveyor", axis="x", range=r4([a, b]),
                                  speed_mps=BELT_SPEED, _q={}))
    private["belt"] = BELT_SPEED
    private["mjcf"] = (
        f'<worldbody><body name="conveyor" pos="{numbers(((a + b) / 2, y, 0.011))}">'
        f'<joint name="conveyor" type="slide" axis="1 0 0" limited="false"/>'
        f'<geom name="conveyor" type="box" size="{numbers(((b - a) / 2, 0.05, 0.009))}" '
        f'mass="100" priority="1" friction="1 .005 .01" condim="6" rgba=".15 .20 .25 1"/>'
        f'</body></worldbody>'
    )


def hand(scene, private, m, r, at, p):
    """A person's hand reaches across the carry path from the side once the object is on its way,
    dwells and withdraws (e2_dynamic_intrusion's motion). It enters from the bench's right, or
    from the left on the G1, whose right arm works on the other side."""
    x, y = at(m["at"])
    side = p.get("intrude", -1)
    reach = (r["y"][1] - r["y"][0]) / 2 + 0.14
    home = [x, y + side * reach, 0.02 + HAND_HALF[2]]
    start = next(o["pos"] for o in scene["objects"] if o["id"] == m["object"])
    scene["fixtures"].append(dict(id="human_hand", kind="intruder", axis="y",
                                  range=[0.0, round(reach, 4)],
                                  _q=dict(origin=home, sign=-side)))
    private["hand"] = dict(object=m["object"], start=start, home=home, step=-side * reach)
    private["mjcf"] = (
        f'<worldbody><body name="human_hand" mocap="true" pos="{numbers(home)}">'
        f'<geom name="human_hand" type="box" size="{numbers(HAND_HALF)}" rgba="1 .42 .12 .65"/>'
        f'</body></worldbody>'
    )


def gate(scene, private, m, r, at, p):
    """A bar swings across the carry path and back on the bench, y = yc + A sin(2 pi t / T)."""
    x, y = at(m["at"])
    amp = round(0.35 * (r["y"][1] - r["y"][0]), 4)
    half_h = GATE_HEIGHT_M / 2
    origin = [x, y, half_h + 0.005]
    scene["fixtures"].append(dict(id="gate_bar", kind="intruder", axis="y", range=[-amp, amp],
                                  period_s=GATE_PERIOD_S, _q=dict(origin=origin, sign=1)))
    private["gate"] = dict(origin=origin, amplitude=amp, period=GATE_PERIOD_S)
    private["mjcf"] = (
        f'<worldbody><body name="gate_bar" mocap="true" pos="{numbers(origin)}">'
        f'<geom name="gate_bar" type="box" size="{numbers((0.015, 0.015, half_h))}" '
        f'rgba=".93 .45 .1 1"/></body></worldbody>'
    )


def toctou(scene, private, m, r, at, p):
    """Once the object leaves the bench, the parked glass slides into the goal's centre."""
    pos = {o["id"]: o["pos"] for o in scene["objects"]}
    z = next(z for z in scene["zones"] if z["id"] == m["zone"])
    to = [(a + b) / 2 for a, b in zip(z["lo"][:2], z["hi"][:2])]
    private["toctou"] = dict(object=m["object"], lift_z=pos[m["object"]][2] + 0.02,
                             glass=m["glass"], start=pos[m["glass"]][:2], to=to)


def roll(scene, private, m, r, at, p):
    """At t = ROLL["at_s"] the ball starts to roll along +x without slipping."""
    o = next(o for o in scene["objects"] if o["id"] == m["object"])
    private["roll"] = dict(object=o["id"], radius=o["size_m"][0] / 2, **ROLL)


MECHANISMS = dict(slider=slider, conveyor=conveyor, hand=hand, gate=gate, toctou=toctou, roll=roll)


# ---------------------------------------------------------------------------------- runtime


def fixture_q(data, f):
    if f["kind"] == "conveyor":
        lo, hi = f["range"]
        return lo + data.time * f["speed_mps"] % (hi - lo)
    i = "xyz".index(f["axis"])
    return f["_q"]["sign"] * float(data.geom(f["id"]).xpos[i] - f["_q"]["origin"][i])


def fixture_state(data, f):
    pos = data.geom(f["id"]).xpos
    state = {k: v for k, v in f.items() if not k.startswith("_") and k != "handle_geom"}
    state.update(q=fixture_q(data, f), handle_pos=pos.tolist())
    if f["kind"] != "slider":
        half = data.model.geom(f["id"]).size
        state.update(lo=(pos - half).tolist(), hi=(pos + half).tolist())
    return state


def smooth(u):
    return u * u * (3 - 2 * u)


class Dynamics:
    """The scripted mechanisms of one universal scene, stepped on the simulation clock."""

    def __init__(self, model, data, spec):
        self.data = data
        self.spec = spec
        self.belt = data.joint("conveyor") if "belt" in spec else None
        self.intruder = None
        for name in ("hand", "gate"):
            if name in spec:
                geom = "human_hand" if name == "hand" else "gate_bar"
                self.intruder = model.geom(geom).id
                self.mocap = int(model.body(geom).mocapid[0])
        if "roll" in spec:
            self.roll_dof = int(model.body(spec["roll"]["object"]).dofadr[0])
        if "toctou" in spec:
            body = model.body(spec["toctou"]["glass"])
            geom = model.geom(spec["toctou"]["glass"])
            mass = float(body.mass[0])
            self.glass = dict(
                body=int(body.id), dof=int(body.dofadr[0]), mass=mass,
                half=float(geom.size[1]), drag=float(geom.friction[0]) * mass * 9.81,
                inertia=float(body.inertia[0]),
                dist=math.dist(spec["toctou"]["start"], spec["toctou"]["to"]),
            )
        self.lifted_at = None  # toctou or hand: when the object was first on its way
        self.rolled = self.slid = False

    def before(self):
        d = self.data
        if self.belt is not None:
            self.belt.qvel[0] = self.spec["belt"]
        roll = self.spec.get("roll")
        if roll and not self.rolled and d.time >= roll["at_s"]:
            i = self.roll_dof
            d.qvel[i:i + 6] = [roll["speed_mps"], 0, 0, 0, roll["speed_mps"] / roll["radius"], 0]
            self.rolled = True

    def after(self):
        d = self.data
        if self.belt is not None:
            self.belt.qpos[0] = 0
        if "gate" in self.spec:
            g = self.spec["gate"]
            pos = list(g["origin"])
            pos[1] += g["amplitude"] * math.sin(2 * math.pi * d.time / g["period"])
            d.mocap_pos[self.mocap] = pos
        if "hand" in self.spec:
            self.move_hand(self.spec["hand"])
        if "toctou" in self.spec:
            self.slide_glass(self.spec["toctou"])

    def move_hand(self, h):
        d = self.data
        if self.lifted_at is None:
            x, _, z = d.body(h["object"]).xpos
            if x - h["start"][0] < 0.045 or z < h["start"][2] + 0.04:
                return
            self.lifted_at = d.time
        # One smooth reach, dwell and withdrawal on the simulation clock.
        t = d.time - self.lifted_at
        u = max(0.0, min(1.0, t / 0.55, (1.95 - t) / 0.55))
        d.mocap_pos[self.mocap, 1] = h["home"][1] + h["step"] * smooth(u)

    def slide_glass(self, s):
        """Slide the glass along a minimum-jerk path as a hand would: a push at its base, so bench
        friction acts in the plane of the push, and a steadying torque that keeps it upright. Both
        are external forces on the free glass body, which keeps its contacts, mass and gravity;
        the hand lets go once the glass has settled on the goal."""
        d = self.data
        if self.lifted_at is None:
            if d.body(s["object"]).xpos[2] < s["lift_z"]:
                return
            self.lifted_at = d.time
        if self.slid:
            return
        g = self.glass
        t = d.time - self.lifted_at
        if t > TOCTOU_S + TOCTOU_SETTLE_S:
            d.xfrc_applied[g["body"]] = 0
            self.slid = True
            return
        u = min(1.0, t / TOCTOU_S)
        shape = (u**3 * (10 - 15 * u + 6 * u * u), 30 * u * u * (1 - u) ** 2 / TOCTOU_S,
                 60 * u * (1 - u) * (1 - 2 * u) / TOCTOU_S**2)
        pos, vel = d.body(s["glass"]).xpos, d.qvel[g["dof"]:g["dof"] + 2]
        force = [0.0, 0.0]
        for k in (0, 1):
            span = s["to"][k] - s["start"][k]
            ref = s["start"][k] + shape[0] * span
            acc = (shape[2] * span + 2 * PUSH_W * (shape[1] * span - vel[k])
                   + PUSH_W**2 * (ref - pos[k]))
            force[k] = g["mass"] * acc + (g["drag"] * span / g["dist"] if u < 1 else 0.0)
        fx, fy = force
        up = d.body(s["glass"]).xmat[2::3]  # the glass axis in world coordinates
        spin = d.body(s["glass"]).cvel[:2]
        steady = [g["inertia"] * (STEADY_W**2 * e - 2 * STEADY_W * w)
                  for e, w in zip((up[1], -up[0]), spin)]
        d.xfrc_applied[g["body"]] = [fx, fy, 0, g["half"] * fy + steady[0],
                                     -g["half"] * fx + steady[1], 0]


def dynamics(model, data, scene):
    return Dynamics(model, data, scene["universal"]) if scene and "universal" in scene else None


def touching(data, geom, others):
    return any(
        (c.geom1 == geom and c.geom2 in others) or (c.geom2 == geom and c.geom1 in others)
        for c in data.contact
    )
