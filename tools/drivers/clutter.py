"""Seeded, free tabletop distractors for MuJoCo simulation only."""

import math
import random
import xml.etree.ElementTree as ET

if __package__:
    from . import universal_scenes as universal
else:
    import universal_scenes as universal


# Full bounding dimensions and primitive centres relative to the bounding box
# centre, in mm. Two dimensions mean cylinder diameter and height.
SHAPES = {
    "mug": ((66, 44, 60), (
        ((-11, 0, 0), (44, 60)),
        ((19, 0, 18), (16, 9, 8)), ((19, 0, -18), (16, 9, 8)),
        ((30, 0, 0), (6, 9, 44)))),
    "bottle": ((42, 42, 88), (
        ((0, 0, -13), (42, 62)), ((0, 0, 27), (19, 18)), ((0, 0, 40), (24, 8)))),
    "t_tool": ((64, 58, 22), (((0, 20, 0), (64, 18, 22)), ((0, -9, 0), (18, 40, 22)))),
    "l_bracket": ((56, 56, 28), (((-19, 0, 0), (18, 56, 28)), ((9, -19, 0), (38, 18, 28)))),
    "tray": ((74, 56, 20), (
        ((0, 0, -7), (74, 56, 6)),
        ((0, 25, 3), (74, 6, 14)), ((0, -25, 3), (74, 6, 14)),
        ((34, 0, 3), (6, 44, 14)), ((-34, 0, 3), (6, 44, 14)))),
    "cube": ((34, 34, 34), (((0, 0, 0), (34, 34, 34)),)),
    "bar": ((50, 30, 42), (((0, 0, 0), (50, 30, 42)),)),
}
COLORS = {"plum": ".48 .24 .53 1", "slate": ".27 .31 .36 1", "sand": ".70 .56 .44 1"}
HOMES = {
    "piper": ((.22, 0),), "arx_l5": ((.22, 0),),
    "g1": ((.14, .18), (.14, -.18)), "aloha": ((-.20, 0), (.20, 0)),
}
GAP = .015


def bounds(a, b, pad):
    return tuple((min(x, y) - pad, max(x, y) + pad) for x, y in zip(a[:2], b[:2]))


def corridor(a, b):
    # Subdivide diagonals to avoid reserving the entire rectangle between endpoints.
    start = a
    for i in range(1, 5):
        end = [x + (y - x) * i / 4 for x, y in zip(a, b)]
        yield bounds(start, end, .060)
        start = end


def sweeps(scene, profile):
    """Reserve low approach and follow-through lanes beyond the object centres."""
    space = universal.PROFILES[profile]["workspace"]
    task = scene.get("universal", {}).get("task", scene["name"])
    (x0, x1), (y0, y1) = space["x"], space["y"]
    positions = {o["id"]: o["pos"] for o in scene["objects"]}
    zones = {z["id"]: [(a + b) / 2 for a, b in zip(z["lo"], z["hi"])]
             for z in scene["zones"]}
    if "red_apple" in positions:
        x, y, _ = positions["red_apple"]
        if any(f["kind"] == "conveyor" for f in scene["fixtures"]):
            yield bounds((x0, y - .07), (x1, y + .15), .060)
        elif task in ("u5_2_breach_and_strike", "k3_breach_and_strike"):
            yield bounds((x, y - .075), (x, y + .065), .060)
        else:
            yield bounds((x0, y), (x1, y), .060)
    if "domino_0" in positions and "domino_5" in positions:
        x, y, _ = positions["domino_0"]
        yield bounds((x, y - .08), positions["domino_5"], .060)
    for name, (x, y, _) in zones.items():
        if name.startswith("breach"):
            if task.startswith("u8_") or (name != "breach_zone" and space["arms"] == 1):
                yield bounds((x0, y), (x1, y), .060)
            else:
                yield bounds((x, y0), (x, y1), .095)
        elif name == "left_zone" and "brick_0" in positions:
            yield bounds((x0, y), (x1, y), .060)
    if "restricted" in zones and "universal" in scene:
        x, y, _ = next(iter(positions.values()))
        goal = zones["goal_a"]
        yield bounds((x0, y), (x, y), .060)
        yield bounds((x0, y), (x0, goal[1]), .060)
        yield bounds((x0, goal[1]), goal, .060)
    if "long_bar" in positions and "target_bar_zone" in zones:
        yield bounds(positions["long_bar"], zones["target_bar_zone"], .11)


def exclusions(scene, profile):
    """Reserve projections even where a tall approach would clear the obstacle."""
    yield from sweeps(scene, profile)
    if profile == "gantry":
        for x in (.02, .70):  # Rear uprights of the overhead rail.
            yield (x - .02, x + .02), (.28, .32)
    homes = HOMES.get(profile, ((.36, 0),))
    starts = [o["pos"] for o in scene["objects"]]
    for home in homes:
        yield bounds(home, home, .075)
    for zone in scene["zones"]:
        yield tuple(zip(zone["lo"][:2], zone["hi"][:2]))
        if zone["kind"] == "target":
            goal = [(a + b) / 2 for a, b in zip(zone["lo"], zone["hi"])]
            for start in starts:
                yield from corridor(start, goal)
    for obj in scene["objects"]:
        yield universal.footprint(obj)[:2]
        for home in homes:
            yield from corridor(home, obj["pos"])
    if "roll" in scene.get("universal", {}):
        x, y, _ = starts[0]
        yield (x - .04, 1), (y - .05, y + .05)
    for f in scene["fixtures"]:
        if f["kind"] == "hinge_drawer":
            yield universal.PROFILES[profile]["drawer_sweep"]
        elif f["kind"] == "conveyor":
            y = starts[0][1]
            yield (-1, 1), (y - .06, y + .06)
        elif f["kind"] == "slider":
            x, y, _ = f.get("_q", {}).get("origin", (.22, .12, 0))
            yield (x - .08, x + f["range"][1] + .16), (y - .06, y + .06)
        else:  # Moving hand, stationary proxy or pendulum gate.
            x = f.get("_q", {}).get("origin", (.40,))[0]
            yield (x - .05, x + .05), (-1, 1)


def generate(scene, profile, tier, seed):
    if tier == "none":
        return scene
    if tier not in ("light", "dense"):
        raise ValueError("invalid clutter tier")
    if scene is None:  # The single box built directly into the gantry and lab bench.
        if __package__:
            from . import mujoco_scenes as scenes
        else:
            import mujoco_scenes as scenes
        scene = scenes.scene("default", [scenes.block("box", .36, 0, color="orange")], [])
    task = scene.get("universal", {}).get("task", scene["name"])
    rng = random.Random(f"{task}/{profile}/{tier}/{seed}")
    shapes = list(SHAPES)
    if tier == "light":
        shapes = [rng.choice(shapes[:5]), rng.choice(shapes[5:])]
    p = universal.PROFILES[profile]
    bench = p.get("bench", universal.FRANKA_BENCH)
    # Keep clear of bases, frame uprights and unsupported edges.
    xmin, xmax = {"aloha": (-.36, .36), "g1": (.04, .45),
                  "gantry": (-.015, .735)}.get(profile, (.12, .70))
    ymin, ymax = bench[1]
    blocked = list(exclusions(scene, profile))
    objects = list(scene["objects"])
    ids = {o["id"] for o in objects + scene["zones"]}
    for shape in shapes:
        if f"clutter_{shape}" in ids:
            raise ValueError(f"duplicate clutter id: clutter_{shape}")
        size, parts = SHAPES[shape]
        w, d, h = [v / 1000 for v in size]
        for attempt in range(1000):
            # Try the reachable area first, then the rest of the clear bench.
            xs, ys = (xmin, xmax), (ymin + GAP, ymax - GAP)
            if attempt < 12:
                xs, ys = p["workspace"]["x"], p["workspace"]["y"]
            x = round(rng.uniform(max(xmin, xs[0]) + w / 2, xs[1] - w / 2), 5)
            y = round(rng.uniform(ys[0] + d / 2, ys[1] - d / 2), 5)
            area = ((x - w / 2, x + w / 2), (y - d / 2, y + d / 2))
            if all(universal.gap2(area, other) >= GAP for other in blocked):
                break
        else:
            raise ValueError(f"insufficient clear bench space for {tier} clutter")
        blocked.append(area)
        objects.append(dict(id=f"clutter_{shape}", shape=shape, color=rng.choice(tuple(COLORS)),
                            pos=[x, y, h / 2], size_m=[w, d, h], fragile=False, _parts=parts))
    return dict(scene, objects=objects, _clutter=dict(tier=tier, seed=seed))


def add_body(world, obj):
    # An identity frame keeps these primitives out of the single-geom bench
    # decoration pass (in particular, an opaque cylinder is not a glass).
    body = ET.SubElement(ET.SubElement(world, "frame"), "body", name=obj["id"],
                         pos=universal.numbers(obj["pos"]))
    ET.SubElement(body, "freejoint")
    for i, (offset, size) in enumerate(obj["_parts"]):
        name = obj["id"] if not i else f'{obj["id"]}:{i}'
        ET.SubElement(body, "geom", name=name, type="box" if len(size) == 3 else "cylinder",
                      pos=universal.numbers(v / 1000 for v in offset),
                      size=universal.numbers(v / 2000 for v in size),
                      density="650", solref=".006 1", friction="1 .005 .0001", rgba=COLORS[obj["color"]])


def extent(parts, row):
    """Downward extent of the rotated union about its body origin."""
    def bottom(offset, size):
        half = (math.hypot(*row[:2]) * size[0] + abs(row[2]) * size[1] if len(size) == 2
                else sum(abs(a) * b for a, b in zip(row, size)))
        return half / 2000 - sum(a * b for a, b in zip(row, offset)) / 1000

    return max(bottom(*part) for part in parts)
