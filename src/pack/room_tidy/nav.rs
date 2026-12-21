//! Deterministic 2D A* navigation with furniture inflation, line-of-sight
//! smoothing, and forward-only bounded drive segmentation.

use crate::{
    Error,
    base::{self, Odom},
};
use serde::Deserialize;
use serde_json::Value;
use std::{cmp::Reverse, collections::BinaryHeap};

/// Assumed half-width of the square room interior (`[-2.0, 2.0]` m on X and Y).
pub(crate) const ROOM_HALF: f64 = 2.0;
/// Chassis circumradius used to inflate static furniture and room walls [m].
pub(crate) const ROBOT_RADIUS: f64 = 0.24;
const GRID_RES: f64 = 0.04;
const GRID_N: usize = 100;
const MAX_PLAN_STEPS: usize = 8;
const EPS: f64 = 1e-9;
const POS_EPS: f64 = 1e-6;

#[derive(Deserialize)]
struct Furniture {
    id: String,
    footprint: Vec<[f64; 2]>,
    z_lo: f64,
    z_hi: f64,
}

/// One bounded relative drive step (`turn_rad` first, then `forward_m >= 0`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct DriveStep {
    pub forward_m: f64,
    pub turn_rad: f64,
}

fn parse_furniture(state: &Value) -> Result<Option<Vec<Furniture>>, Error> {
    let Some(raw) = state.get("furniture").filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let items: Vec<Furniture> = serde_json::from_value(raw.clone())
        .map_err(|_| Error::new("invalid state.furniture entry"))?;
    let valid = items.iter().all(|f| {
        !f.id.trim().is_empty()
            && f.footprint.len() >= 3
            && f.footprint.iter().flatten().all(|c| c.is_finite())
            && f.z_lo.is_finite()
            && f.z_hi.is_finite()
            && f.z_hi > f.z_lo
    });
    if !valid {
        return Err(Error::new("invalid state.furniture geometry"));
    }
    Ok(Some(items))
}

struct NavMap {
    obstacles: Vec<Furniture>,
    occupied: Vec<bool>,
}

impl NavMap {
    fn new(obstacles: Vec<Furniture>) -> Self {
        // Inflate the discrete grid by one cell so line-of-sight smoothing
        // at exact ROBOT_RADIUS cuts cleanly past rounded obstacle corners.
        let grid_clr = ROBOT_RADIUS + GRID_RES - EPS;
        let occupied = (0..GRID_N * GRID_N)
            .map(|i| {
                let c = cell_center(i % GRID_N, i / GRID_N);
                segment_clearance(&obstacles, c, c) < grid_clr
            })
            .collect();
        Self {
            obstacles,
            occupied,
        }
    }

    fn blocked_reason(&self, p: [f64; 2]) -> Error {
        if wall_distance(p) < ROBOT_RADIUS - EPS {
            return Error::new("navigation target is outside the navigable room boundary");
        }
        match self
            .obstacles
            .iter()
            .find(|o| segment_to_polygon(p, p, &o.footprint) < ROBOT_RADIUS - EPS)
        {
            Some(o) => Error::new(format!(
                "navigation target is blocked by furniture '{}'",
                o.id
            )),
            None => Error::new("navigation target is blocked"),
        }
    }

    fn plan_polyline(&self, start: [f64; 2], goal: [f64; 2]) -> Result<Vec<[f64; 2]>, Error> {
        if !start.into_iter().chain(goal).all(f64::is_finite) {
            return Err(Error::new("navigation coordinates must be finite"));
        }
        if segment_clearance(&self.obstacles, goal, goal) < ROBOT_RADIUS - EPS {
            return Err(self.blocked_reason(goal));
        }
        let start_clr = segment_clearance(&self.obstacles, start, start);
        if start_clr <= 0.0 {
            return Err(Error::new(
                "current base pose is inside furniture or outside room",
            ));
        }
        if (goal[0] - start[0]).hypot(goal[1] - start[1]) < POS_EPS {
            return Ok(vec![start]);
        }
        let strict = start_clr >= ROBOT_RADIUS - EPS;
        if strict && segment_clearance(&self.obstacles, start, goal) >= ROBOT_RADIUS - EPS {
            return Ok(vec![start, goal]);
        }
        let s_cell = self.attach_cell(start, !strict).ok_or_else(|| {
            Error::new("current base pose cannot connect to free navigation space")
        })?;
        let g_cell = self
            .attach_cell(goal, false)
            .ok_or_else(|| self.blocked_reason(goal))?;
        let path = self
            .astar(s_cell, g_cell)
            .ok_or_else(|| Error::new("no collision-free path to navigation target"))?;

        let mut raw = vec![start];
        for p in path
            .into_iter()
            .map(|i| cell_center(i % GRID_N, i / GRID_N))
            .chain([goal])
        {
            if raw
                .last()
                .is_none_or(|l| (p[0] - l[0]).hypot(p[1] - l[1]) >= 1e-4)
            {
                raw.push(p);
            }
        }
        Ok(self.smooth(&raw, strict))
    }

    fn attach_cell(&self, p: [f64; 2], escape: bool) -> Option<usize> {
        let bx = ((p[0] + ROOM_HALF) / GRID_RES).floor() as isize;
        let by = ((p[1] + ROOM_HALF) / GRID_RES).floor() as isize;
        let (r, min_clr) = if escape {
            (4, EPS)
        } else {
            (2, ROBOT_RADIUS - EPS)
        };
        let lo = |v: isize| (v - r).max(0) as usize;
        let hi = |v: isize| (v + r).min(GRID_N as isize - 1) as usize;
        (lo(by)..=hi(by))
            .flat_map(|gy| (lo(bx)..=hi(bx)).map(move |gx| (gx, gy)))
            .filter_map(|(gx, gy)| {
                let idx = gy * GRID_N + gx;
                let c = cell_center(gx, gy);
                (!self.occupied[idx] && segment_clearance(&self.obstacles, p, c) >= min_clr).then(
                    || {
                        let d2 = (((c[0] - p[0]).powi(2) + (c[1] - p[1]).powi(2)) * 1e12).round();
                        (d2 as u64, idx)
                    },
                )
            })
            .min()
            .map(|(_, idx)| idx)
    }

    fn astar(&self, s_idx: usize, g_idx: usize) -> Option<Vec<usize>> {
        let mut g_score = vec![u32::MAX; GRID_N * GRID_N];
        let mut parent = vec![u32::MAX; GRID_N * GRID_N];
        let mut closed = vec![false; GRID_N * GRID_N];
        let mut open = BinaryHeap::new();
        let h0 = octile(s_idx, g_idx);
        g_score[s_idx] = 0;
        open.push(Reverse((h0, h0, s_idx)));

        while let Some(Reverse((_, _, cur))) = open.pop() {
            if closed[cur] {
                continue;
            }
            if cur == g_idx {
                let mut path: Vec<usize> =
                    std::iter::successors(Some(cur), |&n| (n != s_idx).then(|| parent[n] as usize))
                        .collect();
                path.reverse();
                return Some(path);
            }
            closed[cur] = true;
            let (cx, cy) = ((cur % GRID_N) as isize, (cur / GRID_N) as isize);
            for dy in -1..=1isize {
                for dx in -1..=1isize {
                    let (nx, ny) = (cx + dx, cy + dy);
                    if (dx == 0 && dy == 0)
                        || !(0..GRID_N as isize).contains(&nx)
                        || !(0..GRID_N as isize).contains(&ny)
                    {
                        continue;
                    }
                    let (ux, uy) = (nx as usize, ny as usize);
                    let n_idx = uy * GRID_N + ux;
                    let diag = dx != 0 && dy != 0;
                    if closed[n_idx]
                        || self.occupied[n_idx]
                        || (diag
                            && (self.occupied[cy as usize * GRID_N + ux]
                                || self.occupied[uy * GRID_N + cx as usize]))
                    {
                        continue;
                    }
                    let next_g = g_score[cur].saturating_add(if diag { 1414 } else { 1000 });
                    if next_g < g_score[n_idx] {
                        g_score[n_idx] = next_g;
                        parent[n_idx] = cur as u32;
                        let h = octile(n_idx, g_idx);
                        open.push(Reverse((next_g.saturating_add(h), h, n_idx)));
                    }
                }
            }
        }
        None
    }

    fn smooth(&self, raw: &[[f64; 2]], strict: bool) -> Vec<[f64; 2]> {
        let mut i = usize::from(!strict && raw.len() > 2);
        let mut out = raw[..=i].to_vec();
        while i + 1 < raw.len() {
            i = (i + 2..raw.len())
                .rev()
                .find(|&j| segment_clearance(&self.obstacles, raw[i], raw[j]) >= ROBOT_RADIUS - EPS)
                .unwrap_or(i + 1);
            out.push(raw[i]);
        }
        out
    }
}

fn polyline_to_drives(
    start_yaw: f64,
    goal_yaw: f64,
    polyline: &[[f64; 2]],
) -> Result<Vec<DriveStep>, Error> {
    if !start_yaw.is_finite() || !goal_yaw.is_finite() {
        return Err(Error::new("navigation yaw must be finite"));
    }
    let mk = |forward_m, turn_rad| DriveStep {
        forward_m,
        turn_rad,
    };
    let mut steps = Vec::new();
    let mut yaw = start_yaw;
    for w in polyline.windows(2) {
        let (dx, dy) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
        let dist = dx.hypot(dy);
        if dist < POS_EPS {
            continue;
        }
        let heading = dy.atan2(dx);
        let turn = base::wrap(heading - yaw);
        let mut n = (dist / base::MAX_FORWARD).ceil().max(1.0) as usize;
        while dist / n as f64 > base::MAX_FORWARD {
            n += 1;
        }
        let piece = (dist / n as f64).min(base::MAX_FORWARD);
        let lead = if turn.abs() <= base::MAX_TURN + EPS {
            turn
        } else {
            steps.push(mk(0.0, turn * 0.5));
            turn * 0.5
        };
        steps.push(mk(piece, if lead.abs() < POS_EPS { 0.0 } else { lead }));
        steps.resize(steps.len() + n - 1, mk(piece, 0.0));
        yaw = heading;
    }
    let end_turn = base::wrap(goal_yaw - yaw);
    if end_turn.abs() >= POS_EPS {
        let k = (end_turn.abs() / base::MAX_TURN).ceil().max(1.0) as usize;
        steps.resize(steps.len() + k, mk(0.0, end_turn / k as f64));
    }
    if steps.is_empty() {
        steps.push(mk(0.0, 0.0));
    }
    if steps.len() > MAX_PLAN_STEPS {
        return Err(Error::new(format!(
            "planned route requires {} steps, exceeding the {MAX_PLAN_STEPS}-step plan limit; move to an intermediate waypoint first",
            steps.len()
        )));
    }
    for s in &steps {
        base::check(s.forward_m, s.turn_rad).map_err(Error::new)?;
    }
    Ok(steps)
}

/// Plan forward-only bounded `drive` steps from `base` to `goal = [x, y, yaw]`
/// using `state.furniture` when present. Returns `Ok(None)` when absent/null.
pub(crate) fn plan_to_pose(
    state: &Value,
    base: Odom,
    goal: [f64; 3],
) -> Result<Option<Vec<DriveStep>>, Error> {
    let Some(furniture) = parse_furniture(state)? else {
        return Ok(None);
    };
    let map = NavMap::new(furniture);
    let poly = map.plan_polyline([base.x, base.y], [goal[0], goal[1]])?;
    Ok(Some(polyline_to_drives(base.yaw, goal[2], &poly)?))
}

fn cell_center(gx: usize, gy: usize) -> [f64; 2] {
    [
        -ROOM_HALF + (gx as f64 + 0.5) * GRID_RES,
        -ROOM_HALF + (gy as f64 + 0.5) * GRID_RES,
    ]
}

fn octile(a: usize, b: usize) -> u32 {
    let dx = (a % GRID_N).abs_diff(b % GRID_N) as u32;
    let dy = (a / GRID_N).abs_diff(b / GRID_N) as u32;
    (dx.max(dy) - dx.min(dy)) * 1000 + dx.min(dy) * 1414
}

fn wall_distance(p: [f64; 2]) -> f64 {
    (ROOM_HALF - p[0].abs())
        .min(ROOM_HALF - p[1].abs())
        .max(0.0)
}

fn segment_clearance(obstacles: &[Furniture], a: [f64; 2], b: [f64; 2]) -> f64 {
    let wall = wall_distance(a).min(wall_distance(b));
    obstacles
        .iter()
        .map(|o| segment_to_polygon(a, b, &o.footprint))
        .fold(wall, f64::min)
}

fn point_to_segment_sq(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (abx, aby) = (b[0] - a[0], b[1] - a[1]);
    let len_sq = abx * abx + aby * aby;
    let t = if len_sq <= 1e-24 {
        0.0
    } else {
        (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0)
    };
    (p[0] - (a[0] + t * abx)).powi(2) + (p[1] - (a[1] + t * aby)).powi(2)
}

fn point_in_polygon(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    poly.iter().enumerate().fold(false, |inside, (i, &b)| {
        let a = poly[(i + poly.len() - 1) % poly.len()];
        inside
            ^ ((a[1] > p[1]) != (b[1] > p[1])
                && p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]))
    })
}

fn segments_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let cross = |o: [f64; 2], u: [f64; 2], v: [f64; 2]| {
        (u[0] - o[0]) * (v[1] - o[1]) - (u[1] - o[1]) * (v[0] - o[0])
    };
    let on = |u: [f64; 2], v: [f64; 2], p: [f64; 2]| {
        (u[0].min(v[0]) - 1e-12..=u[0].max(v[0]) + 1e-12).contains(&p[0])
            && (u[1].min(v[1]) - 1e-12..=u[1].max(v[1]) + 1e-12).contains(&p[1])
    };
    let (o1, o2, o3, o4) = (
        cross(a, b, c),
        cross(a, b, d),
        cross(c, d, a),
        cross(c, d, b),
    );
    (o1 * o2 < 0.0 && o3 * o4 < 0.0)
        || (o1.abs() <= 1e-12 && on(a, b, c))
        || (o2.abs() <= 1e-12 && on(a, b, d))
        || (o3.abs() <= 1e-12 && on(c, d, a))
        || (o4.abs() <= 1e-12 && on(c, d, b))
}

fn segment_to_polygon(p0: [f64; 2], p1: [f64; 2], poly: &[[f64; 2]]) -> f64 {
    if point_in_polygon(p0, poly) || point_in_polygon(p1, poly) {
        return 0.0;
    }
    let mut min_sq = f64::INFINITY;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if segments_intersect(p0, p1, a, b) {
            return 0.0;
        }
        min_sq = min_sq
            .min(point_to_segment_sq(p0, a, b))
            .min(point_to_segment_sq(p1, a, b))
            .min(point_to_segment_sq(a, p0, p1));
    }
    if min_sq <= 1e-18 { 0.0 } else { min_sq.sqrt() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    type Seg = ([f64; 2], [f64; 2]);

    fn rect_json(id: &str, cx: f64, cy: f64, hx: f64, hy: f64) -> Value {
        json!({
            "id": id,
            "footprint": [
                [cx - hx, cy - hy],
                [cx + hx, cy - hy],
                [cx + hx, cy + hy],
                [cx - hx, cy + hy]
            ],
            "z_lo": 0.0,
            "z_hi": 0.8
        })
    }

    fn room_state() -> Value {
        json!({
            "furniture": [
                rect_json("desk", 1.25, 0.0, 0.30, 0.55),
                rect_json("shelf", 0.0, 1.325, 0.45, 0.225),
                rect_json("coffee_table", -1.20, 0.0, 0.30, 0.45),
                rect_json("trash_bin", 0.0, -1.25, 0.25, 0.20),
            ]
        })
    }

    fn odom(x: f64, y: f64, yaw: f64) -> Odom {
        Odom {
            x,
            y,
            yaw,
            lin: 0.0,
            ang: 0.0,
        }
    }

    fn simulate(start: Odom, steps: &[DriveStep]) -> ([f64; 3], Vec<Seg>) {
        let (mut x, mut y, mut yaw) = (start.x, start.y, start.yaw);
        let mut segs = Vec::new();
        for s in steps {
            base::check(s.forward_m, s.turn_rad).unwrap();
            assert!(s.forward_m >= 0.0, "forward-only drive violated: {s:?}");
            yaw = base::wrap(yaw + s.turn_rad);
            let (sin, cos) = yaw.sin_cos();
            let (nx, ny) = (x + s.forward_m * cos, y + s.forward_m * sin);
            if s.forward_m > 0.0 {
                segs.push(([x, y], [nx, ny]));
            }
            (x, y) = (nx, ny);
        }
        ([x, y, yaw], segs)
    }

    fn assert_pose(actual: [f64; 3], expected: [f64; 3]) {
        assert!((actual[0] - expected[0]).hypot(actual[1] - expected[1]) < 1e-4);
        assert!(base::wrap(actual[2] - expected[2]).abs() < 1e-4);
    }

    #[test]
    fn detours_around_obstacle_forward_only_and_hits_goal_yaw() {
        let state = json!({"furniture": [rect_json("island", 0.0, 0.0, 0.16, 0.16)]});
        let obstacles = parse_furniture(&state).unwrap().unwrap();
        let start = odom(-0.65, 0.0, PI);
        let goal = [0.65, 0.0, -FRAC_PI_2];

        let steps = plan_to_pose(&state, start, goal).unwrap().unwrap();
        assert!((1..=MAX_PLAN_STEPS).contains(&steps.len()));
        assert_eq!(steps, plan_to_pose(&state, start, goal).unwrap().unwrap());

        let (end, segs) = simulate(start, &steps);
        assert_pose(end, goal);
        assert!(segs.iter().any(|(_, b)| b[1].abs() > 0.35));
        for (a, b) in segs {
            assert!(segment_clearance(&obstacles, a, b) >= ROBOT_RADIUS - EPS);
        }
    }

    #[test]
    fn all_room_station_pairs_plan_forward_only_within_eight_steps() {
        let state = room_state();
        let obstacles = parse_furniture(&state).unwrap().unwrap();
        let stations = [
            [-0.10, -0.10, FRAC_PI_4],
            [0.65, -0.26, 0.0],
            [-0.21, 0.80, FRAC_PI_2],
            [-0.60, 0.0, PI],
            [0.0, -0.785, -FRAC_PI_2],
        ];
        for from in stations {
            for to in stations {
                let start = odom(from[0], from[1], from[2]);
                let steps = plan_to_pose(&state, start, to).unwrap().unwrap();
                assert!((1..=MAX_PLAN_STEPS).contains(&steps.len()));
                let (end, segs) = simulate(start, &steps);
                assert_pose(end, to);
                for (a, b) in segs {
                    assert!(segment_clearance(&obstacles, a, b) >= ROBOT_RADIUS - EPS);
                }
            }
        }
    }

    #[test]
    fn rejects_blocked_wall_unreachable_and_over_eight_step_routes() {
        let wall = json!({"furniture": [rect_json("divider", 0.0, 0.0, 2.0, 0.15)]});
        let start = odom(0.0, -1.0, 0.0);
        assert!(
            plan_to_pose(&wall, start, [0.0, 0.0, 0.0])
                .unwrap_err()
                .to_string()
                .contains("blocked by furniture 'divider'")
        );
        assert!(
            plan_to_pose(&wall, start, [1.9, -1.0, 0.0])
                .unwrap_err()
                .to_string()
                .contains("room boundary")
        );
        assert!(
            plan_to_pose(&wall, start, [0.0, 1.0, 0.0])
                .unwrap_err()
                .to_string()
                .contains("no collision-free path")
        );

        let maze = json!({
            "furniture": [
                rect_json("a", -0.45, -0.45, 1.55, 0.08),
                rect_json("b", 0.45, 0.45, 1.55, 0.08),
            ]
        });
        assert!(
            plan_to_pose(&maze, odom(-1.4, -1.4, 0.0), [1.4, 1.4, 0.0])
                .unwrap_err()
                .to_string()
                .contains("exceeding the 8-step plan limit")
        );
    }

    #[test]
    fn missing_furniture_returns_none_and_minor_start_drift_recovers() {
        let start = odom(0.0, 0.0, 0.0);
        assert_eq!(
            plan_to_pose(&json!({}), start, [0.5, 0.0, 0.0]).unwrap(),
            None
        );
        assert!(parse_furniture(&json!({"furniture": "bad"})).is_err());

        let state = room_state();
        let drifted = odom(0.72, 0.0, 0.0);
        let goal = [-0.60, 0.0, PI];
        let steps = plan_to_pose(&state, drifted, goal).unwrap().unwrap();
        let (end, _) = simulate(drifted, &steps);
        assert_pose(end, goal);
    }
}
