//! Kinematics from a URDF: the pose of every link, an arm's TCP, damped least-squares IK of the arm joints, and
//! the joint torques that hold the robot against gravity. Joint values are a vector indexed like the URDF's
//! joints (see [`Kinematics::joint`]); fixed joints ignore theirs.

use std::f64::consts::PI;

use crate::Error;

pub type Vec3 = [f64; 3];
pub type Mat3 = [[f64; 3]; 3];

const GRAVITY: Vec3 = [0.0, 0.0, -9.81];

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: Vec3, k: f64) -> Vec3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

fn mat_vec(m: &Mat3, v: Vec3) -> Vec3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

fn transpose(m: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

const EYE: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// URDF convention: R = Rz(yaw) Ry(pitch) Rx(roll).
fn rpy(r: f64, p: f64, y: f64) -> Mat3 {
    let (sr, cr, sp, cp, sy, cy) = (r.sin(), r.cos(), p.sin(), p.cos(), y.sin(), y.cos());
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

/// Rotation by `angle` about the unit vector `a` (Rodrigues).
fn axis_angle(a: Vec3, angle: f64) -> Mat3 {
    let (s, c) = angle.sin_cos();
    let k: Mat3 = [[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]];
    let kk = mat_mul(&k, &k);
    std::array::from_fn(|i| std::array::from_fn(|j| EYE[i][j] + s * k[i][j] + (1.0 - c) * kk[i][j]))
}

/// The rotation vector (axis times angle) of `r`.
pub fn rot_log(r: &Mat3) -> Vec3 {
    let c = ((r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0);
    let angle = c.acos();
    let v = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    if angle < 1e-9 {
        return scale(v, 0.5);
    }
    if PI - angle < 1e-6 {
        // sin is ~0: the axis from the diagonal
        let i = (0..3)
            .max_by(|&a, &b| r[a][a].total_cmp(&r[b][b]))
            .unwrap_or(0);
        let ai = ((r[i][i] + 1.0) / 2.0).sqrt();
        let axis: Vec3 = std::array::from_fn(|k| if k == i { ai } else { r[i][k] / (2.0 * ai) });
        return scale(axis, angle);
    }
    scale(v, angle / (2.0 * angle.sin()))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub p: Vec3,
    pub r: Mat3,
}

impl Pose {
    pub const IDENTITY: Pose = Pose {
        p: [0.0; 3],
        r: EYE,
    };

    pub fn mul(&self, o: &Pose) -> Pose {
        Pose {
            p: add(self.p, mat_vec(&self.r, o.p)),
            r: mat_mul(&self.r, &o.r),
        }
    }

    pub fn inverse(&self) -> Pose {
        let r = transpose(&self.r);
        Pose {
            p: scale(mat_vec(&r, self.p), -1.0),
            r,
        }
    }

    pub fn from_xyzw(p: Vec3, q: [f64; 4]) -> Pose {
        let n = q.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-12);
        let [x, y, z, w] = q.map(|v| v / n);
        let r = [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ];
        Pose { p, r }
    }

    /// Orientation as a unit quaternion x, y, z, w with w >= 0.
    pub fn quat_xyzw(&self) -> [f64; 4] {
        let r = &self.r;
        let t = r[0][0] + r[1][1] + r[2][2];
        let q = if t > 0.0 {
            let s = (t + 1.0).sqrt() * 2.0;
            [
                (r[2][1] - r[1][2]) / s,
                (r[0][2] - r[2][0]) / s,
                (r[1][0] - r[0][1]) / s,
                0.25 * s,
            ]
        } else if r[0][0] > r[1][1] && r[0][0] > r[2][2] {
            let s = (1.0 + r[0][0] - r[1][1] - r[2][2]).sqrt() * 2.0;
            [
                0.25 * s,
                (r[0][1] + r[1][0]) / s,
                (r[0][2] + r[2][0]) / s,
                (r[2][1] - r[1][2]) / s,
            ]
        } else if r[1][1] > r[2][2] {
            let s = (1.0 + r[1][1] - r[0][0] - r[2][2]).sqrt() * 2.0;
            [
                (r[0][1] + r[1][0]) / s,
                0.25 * s,
                (r[1][2] + r[2][1]) / s,
                (r[0][2] - r[2][0]) / s,
            ]
        } else {
            let s = (1.0 + r[2][2] - r[0][0] - r[1][1]).sqrt() * 2.0;
            [
                (r[0][2] + r[2][0]) / s,
                (r[1][2] + r[2][1]) / s,
                0.25 * s,
                (r[1][0] - r[0][1]) / s,
            ]
        };
        if q[3] < 0.0 { q.map(|v| -v) } else { q }
    }

    /// The pose a fraction `s` of the way to `to`: position on the straight line, rotation about one axis.
    pub fn interpolate(&self, to: &Pose, s: f64) -> Pose {
        let delta = rot_log(&mat_mul(&transpose(&self.r), &to.r));
        let angle = norm(delta);
        let r = if angle < 1e-12 {
            self.r
        } else {
            mat_mul(&self.r, &axis_angle(scale(delta, 1.0 / angle), s * angle))
        };
        Pose {
            p: add(self.p, scale(sub(to.p, self.p), s)),
            r,
        }
    }

    /// Position error [m] and rotation error [rad] of `self` from `target`.
    pub fn error_to(&self, target: &Pose) -> (f64, f64) {
        let r = mat_mul(&target.r, &transpose(&self.r));
        (norm(sub(target.p, self.p)), norm(rot_log(&r)))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Fixed,
    Revolute,
    Prismatic,
}

#[derive(Clone, Debug)]
struct Joint {
    name: String,
    kind: Kind,
    parent: usize,
    child: usize,
    origin: Pose,
    axis: Vec3,
    lower: f64,
    upper: f64,
}

#[derive(Clone, Debug)]
struct Link {
    name: String,
    mass: f64,
    com: Vec3,
}

/// World (robot base) poses of every link, and of every joint's axis.
pub struct Frames {
    pub links: Vec<Pose>,
    /// Per joint: a point on its axis and the axis direction.
    pub axes: Vec<(Vec3, Vec3)>,
}

pub struct Kinematics {
    links: Vec<Link>,
    /// In an order where a joint's parent link is placed before it.
    joints: Vec<Joint>,
    /// Per joint: the links it moves.
    moved: Vec<Vec<usize>>,
}

/// One arm: its joints (shoulder to wrist), the link the TCP is fixed to, and the TCP in that link.
#[derive(Clone, Debug)]
pub struct Arm {
    pub joints: [usize; 7],
    pub tip: usize,
    pub tcp: Pose,
    pub lower: [f64; 7],
    pub upper: [f64; 7],
}

/// IK found no joint values within the limits for a pose; the closest it came.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unreachable {
    pub pos_mm: f64,
    pub rot_deg: f64,
}

fn floats(s: Option<&str>) -> Vec3 {
    let v: Vec<f64> = s
        .unwrap_or("")
        .split_whitespace()
        .filter_map(|x| x.parse().ok())
        .collect();
    [0, 1, 2].map(|i| v.get(i).copied().unwrap_or(0.0))
}

fn origin(node: Option<roxmltree::Node>) -> Pose {
    let Some(o) = node else { return Pose::IDENTITY };
    let [r, p, y] = floats(o.attribute("rpy"));
    Pose {
        p: floats(o.attribute("xyz")),
        r: rpy(r, p, y),
    }
}

fn child<'a>(n: roxmltree::Node<'a, 'a>, tag: &str) -> Option<roxmltree::Node<'a, 'a>> {
    n.children().find(|c| c.has_tag_name(tag))
}

impl Kinematics {
    pub fn from_urdf(text: &str) -> Result<Self, Error> {
        let doc = roxmltree::Document::parse(text).map_err(|e| Error::new(format!("URDF: {e}")))?;
        let robot = doc.root_element();
        let links: Vec<Link> = robot
            .children()
            .filter(|n| n.has_tag_name("link"))
            .map(|n| {
                let inertial = child(n, "inertial");
                let mass = inertial
                    .and_then(|i| child(i, "mass"))
                    .and_then(|m| m.attribute("value"))
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(0.0);
                let com = origin(inertial.and_then(|i| child(i, "origin"))).p;
                Link {
                    name: n.attribute("name").unwrap_or("").to_string(),
                    mass,
                    com,
                }
            })
            .collect();
        let index = |name: Option<&str>| {
            let name = name.unwrap_or("");
            links
                .iter()
                .position(|l| l.name == name)
                .ok_or_else(|| Error::new(format!("URDF: no link {name}")))
        };
        let mut joints = Vec::new();
        for n in robot.children().filter(|n| n.has_tag_name("joint")) {
            let name = n.attribute("name").unwrap_or("").to_string();
            let kind = match n.attribute("type") {
                Some("revolute" | "continuous") => Kind::Revolute,
                Some("prismatic") => Kind::Prismatic,
                _ => Kind::Fixed, // fixed, floating, planar: the base does not move here
            };
            let limit = child(n, "limit");
            let bound = |a: &str, default: f64| {
                limit
                    .and_then(|l| l.attribute(a))
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(default)
            };
            let continuous = n.attribute("type") == Some("continuous");
            let axis = child(n, "axis").map_or([1.0, 0.0, 0.0], |a| floats(a.attribute("xyz")));
            let len = norm(axis);
            if kind != Kind::Fixed && len < 1e-9 {
                return Err(Error::new(format!("URDF: joint {name} has no axis")));
            }
            joints.push(Joint {
                kind,
                parent: index(child(n, "parent").and_then(|p| p.attribute("link")))?,
                child: index(child(n, "child").and_then(|c| c.attribute("link")))?,
                origin: origin(child(n, "origin")),
                axis: if kind == Kind::Fixed {
                    axis
                } else {
                    scale(axis, 1.0 / len)
                },
                lower: if continuous {
                    f64::NEG_INFINITY
                } else {
                    bound("lower", f64::NEG_INFINITY)
                },
                upper: if continuous {
                    f64::INFINITY
                } else {
                    bound("upper", f64::INFINITY)
                },
                name,
            });
        }
        // Order: from the root(s) outwards.
        let mut placed: Vec<bool> = links.iter().map(|_| true).collect();
        for j in &joints {
            placed[j.child] = false;
        }
        let mut ordered = Vec::with_capacity(joints.len());
        while !joints.is_empty() {
            let Some(i) = joints.iter().position(|j| placed[j.parent]) else {
                return Err(Error::new("URDF: the joints do not form a tree"));
            };
            let j = joints.swap_remove(i);
            placed[j.child] = true;
            ordered.push(j);
        }
        let moved = (0..ordered.len())
            .map(|j| {
                let mut out = vec![ordered[j].child];
                // children come after their parent joint in `ordered`
                for later in &ordered[j + 1..] {
                    if out.contains(&later.parent) {
                        out.push(later.child);
                    }
                }
                out
            })
            .collect();
        Ok(Kinematics {
            links,
            joints: ordered,
            moved,
        })
    }

    pub fn joint_count(&self) -> usize {
        self.joints.len()
    }

    pub fn joint(&self, name: &str) -> Result<usize, Error> {
        self.joints
            .iter()
            .position(|j| j.name == name)
            .ok_or_else(|| Error::new(format!("URDF: no joint {name}")))
    }

    pub fn link(&self, name: &str) -> Result<usize, Error> {
        self.links
            .iter()
            .position(|l| l.name == name)
            .ok_or_else(|| Error::new(format!("URDF: no link {name}")))
    }

    pub fn forward(&self, q: &[f64]) -> Frames {
        let mut links = vec![Pose::IDENTITY; self.links.len()];
        let mut axes = Vec::with_capacity(self.joints.len());
        for (i, j) in self.joints.iter().enumerate() {
            let frame = links[j.parent].mul(&j.origin);
            let v = q.get(i).copied().unwrap_or(0.0);
            let motion = match j.kind {
                Kind::Fixed => Pose::IDENTITY,
                Kind::Revolute => Pose {
                    p: [0.0; 3],
                    r: axis_angle(j.axis, v),
                },
                Kind::Prismatic => Pose {
                    p: scale(j.axis, v),
                    r: EYE,
                },
            };
            axes.push((frame.p, mat_vec(&frame.r, j.axis)));
            links[j.child] = frame.mul(&motion);
        }
        Frames { links, axes }
    }

    /// Torques (forces for prismatic joints) the joints must apply to hold the robot still against gravity, with
    /// the base level.
    pub fn gravity(&self, frames: &Frames, joints: &[usize]) -> Vec<f64> {
        joints
            .iter()
            .map(|&j| {
                let (point, axis) = frames.axes[j];
                let mut torque = [0.0; 3];
                let mut force = [0.0; 3];
                for &l in &self.moved[j] {
                    let link = &self.links[l];
                    let pose = &frames.links[l];
                    let com = add(pose.p, mat_vec(&pose.r, link.com));
                    let f = scale(GRAVITY, link.mass);
                    torque = add(torque, cross(sub(com, point), f));
                    force = add(force, f);
                }
                match self.joints[j].kind {
                    Kind::Revolute => -dot(axis, torque),
                    Kind::Prismatic => -dot(axis, force),
                    Kind::Fixed => 0.0,
                }
            })
            .collect()
    }

    pub fn arm(&self, joints: [&str; 7], tip: &str, tcp: Pose) -> Result<Arm, Error> {
        let mut idx = [0; 7];
        for (k, name) in joints.iter().enumerate() {
            idx[k] = self.joint(name)?;
            if self.joints[idx[k]].kind != Kind::Revolute {
                return Err(Error::new(format!("URDF: {name} is not a revolute joint")));
            }
        }
        Ok(Arm {
            joints: idx,
            tip: self.link(tip)?,
            tcp,
            lower: idx.map(|j| self.joints[j].lower),
            upper: idx.map(|j| self.joints[j].upper),
        })
    }

    pub fn tcp(&self, arm: &Arm, frames: &Frames) -> Pose {
        frames.links[arm.tip].mul(&arm.tcp)
    }

    /// Arm joint values that put the TCP at `target`, every joint at least `margin` inside its limits. The other
    /// joints stay as in `q`; the search starts from the arm's values in `q`.
    pub fn ik(
        &self,
        arm: &Arm,
        q: &[f64],
        target: &Pose,
        margin: f64,
    ) -> Result<[f64; 7], Unreachable> {
        self.solve(arm, q, target, margin, true)
    }

    /// Like [`Kinematics::ik`], but only from the arm's values in `q`: for a target close to the current pose,
    /// a solution on the same branch, never a jump to another configuration.
    pub fn ik_near(
        &self,
        arm: &Arm,
        q: &[f64],
        target: &Pose,
        margin: f64,
    ) -> Result<[f64; 7], Unreachable> {
        self.solve(arm, q, target, margin, false)
    }

    fn solve(
        &self,
        arm: &Arm,
        q: &[f64],
        target: &Pose,
        margin: f64,
        restarts: bool,
    ) -> Result<[f64; 7], Unreachable> {
        let lo: [f64; 7] = std::array::from_fn(|k| arm.lower[k] + margin);
        let hi: [f64; 7] = std::array::from_fn(|k| arm.upper[k] - margin);
        let start: [f64; 7] = std::array::from_fn(|k| q[arm.joints[k]].clamp(lo[k], hi[k]));
        let mid: [f64; 7] = std::array::from_fn(|k| {
            if lo[k].is_finite() && hi[k].is_finite() {
                (lo[k] + hi[k]) / 2.0
            } else {
                0.0
            }
        });
        let mut seeds = vec![start];
        for (k, d) in [
            (0, 0.6),
            (0, -0.6),
            (2, 0.8),
            (2, -0.8),
            (4, 1.0),
            (4, -1.0),
        ] {
            let mut s = start;
            s[k] = (s[k] + d).clamp(lo[k], hi[k]);
            seeds.push(s);
        }
        seeds.insert(1, mid);
        if !restarts {
            seeds.truncate(1);
        }
        let mut best = Unreachable {
            pos_mm: f64::INFINITY,
            rot_deg: f64::INFINITY,
        };
        let mut work = q.to_vec();
        for seed in seeds {
            let (sol, pos, rot) = self.dls(arm, &mut work, seed, target, &lo, &hi);
            if pos <= 1e-3 && rot <= 0.01 {
                return Ok(sol);
            }
            if pos * 1e3 + rot.to_degrees() < best.pos_mm + best.rot_deg {
                best = Unreachable {
                    pos_mm: pos * 1e3,
                    rot_deg: rot.to_degrees(),
                };
            }
        }
        Err(best)
    }

    fn dls(
        &self,
        arm: &Arm,
        q: &mut [f64],
        seed: [f64; 7],
        target: &Pose,
        lo: &[f64; 7],
        hi: &[f64; 7],
    ) -> ([f64; 7], f64, f64) {
        const W: f64 = 0.2; // [m / rad]: weight of the orientation error
        let mut x = seed;
        let (mut pos, mut rot) = (f64::INFINITY, f64::INFINITY);
        for _ in 0..300 {
            for k in 0..7 {
                q[arm.joints[k]] = x[k];
            }
            let frames = self.forward(q);
            let tcp = self.tcp(arm, &frames);
            let ep = sub(target.p, tcp.p);
            let er = rot_log(&mat_mul(&target.r, &transpose(&tcp.r)));
            (pos, rot) = (norm(ep), norm(er));
            if pos <= 1e-4 && rot <= 1e-3 {
                break;
            }
            let e = [ep[0], ep[1], ep[2], W * er[0], W * er[1], W * er[2]];
            let cols: [[f64; 6]; 7] = std::array::from_fn(|k| {
                let (point, axis) = frames.axes[arm.joints[k]];
                let v = cross(axis, sub(tcp.p, point));
                [v[0], v[1], v[2], W * axis[0], W * axis[1], W * axis[2]]
            });
            // A joint on its bound that the step would push further out is left out, and the step solved again
            // with the others; otherwise the step stalls short of the target with that joint pinned.
            let mut free = [true; 7];
            let mut dx = loop {
                let Some(dx) = dls_step(&cols, &free, e) else {
                    return (x, pos, rot);
                };
                let pinned = (0..7).find(|&k| {
                    free[k] && ((x[k] <= lo[k] && dx[k] < 0.0) || (x[k] >= hi[k] && dx[k] > 0.0))
                });
                match pinned {
                    Some(k) => free[k] = false,
                    None => break dx,
                }
            };
            let n = dx.iter().map(|v| v * v).sum::<f64>().sqrt();
            if n > 0.2 {
                dx = dx.map(|v| v * 0.2 / n);
            }
            for k in 0..7 {
                x[k] = (x[k] + dx[k]).clamp(lo[k], hi[k]);
            }
        }
        (x, pos, rot)
    }
}

/// Gaussian elimination with partial pivoting.
/// One damped least-squares step over the free joints: (J J^T + lambda^2 I) y = e, dx = J^T y.
fn dls_step(cols: &[[f64; 6]; 7], free: &[bool; 7], e: [f64; 6]) -> Option<[f64; 7]> {
    const LAMBDA: f64 = 0.02;
    let mut a = [[0.0; 6]; 6];
    for (r, row) in a.iter_mut().enumerate() {
        for (c, v) in row.iter_mut().enumerate() {
            *v = cols
                .iter()
                .zip(free)
                .filter(|(_, f)| **f)
                .map(|(col, _)| col[r] * col[c])
                .sum::<f64>()
                + if r == c { LAMBDA * LAMBDA } else { 0.0 };
        }
    }
    let y = solve6(a, e)?;
    Some(std::array::from_fn(|k| {
        if free[k] {
            (0..6).map(|r| cols[k][r] * y[r]).sum()
        } else {
            0.0
        }
    }))
}

fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for c in 0..6 {
        let p = (c..6).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-12 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        let pivot = a[c];
        for r in c + 1..6 {
            let f = a[r][c] / pivot[c];
            for (v, p) in a[r][c..].iter_mut().zip(&pivot[c..]) {
                *v -= f * p;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 6];
    for r in (0..6).rev() {
        x[r] = (b[r] - (r + 1..6).map(|k| a[r][k] * x[k]).sum::<f64>()) / a[r][r];
    }
    Some(x)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A small two-arm robot with the G1-D's joint and link names (not its geometry): base, two-stage lift,
    /// waist pitch and yaw, two 7-joint arms hanging down, a Dex1 base on each wrist, 1 kg per arm link.
    pub fn test_urdf() -> String {
        let mut s = String::from(r#"<robot name="t"><link name="AGV_link"/>"#);
        let mut link = |name: &str, mass: f64, com_z: f64| {
            s.push_str(&format!(
                r#"<link name="{name}"><inertial><origin xyz="0 0 {com_z}"/><mass value="{mass}"/></inertial></link>"#
            ));
        };
        for l in ["LZ_mt_link", "LZ_it_link", "pitch_link", "torso_link"] {
            link(l, 0.0, 0.0);
        }
        for side in ["left", "right"] {
            for l in [
                "shoulder_pitch",
                "shoulder_roll",
                "shoulder_yaw",
                "elbow",
                "wrist_roll",
                "wrist_pitch",
                "wrist_yaw",
            ] {
                link(&format!("{side}_{l}_link"), 1.0, -0.05);
            }
            link(&format!("{side}_dex1_base_link"), 0.0, 0.0);
        }
        let mut joint = |name: &str,
                         kind: &str,
                         parent: &str,
                         child: &str,
                         xyz: &str,
                         rpy: &str,
                         axis: &str,
                         lim: (f64, f64)| {
            s.push_str(&format!(
                r#"<joint name="{name}" type="{kind}"><parent link="{parent}"/><child link="{child}"/><origin xyz="{xyz}" rpy="{rpy}"/><axis xyz="{axis}"/><limit lower="{}" upper="{}" effort="10" velocity="3"/></joint>"#,
                lim.0, lim.1
            ));
        };
        joint(
            "LZ_mt_Joint",
            "prismatic",
            "AGV_link",
            "LZ_mt_link",
            "0 0 0.5",
            "0 0 0",
            "0 0 1",
            (0.0, 0.25),
        );
        joint(
            "LZ_it_Joint",
            "prismatic",
            "LZ_mt_link",
            "LZ_it_link",
            "0 0 0",
            "0 0 0",
            "0 0 1",
            (0.0, 0.25),
        );
        joint(
            "Yaw_Joint",
            "revolute",
            "LZ_it_link",
            "pitch_link",
            "0 0 0.1",
            "0 0 0",
            "0 1 0",
            (-0.1, 0.8),
        );
        joint(
            "torso_Joint",
            "revolute",
            "pitch_link",
            "torso_link",
            "0 0 0.3",
            "0 0 0",
            "0 0 1",
            (-1.0, 1.0),
        );
        for (side, y) in [("left", 0.15), ("right", -0.15)] {
            let chain = [
                ("shoulder_pitch", "0 1 0", format!("0 {y} 0.2"), (-2.5, 2.5)),
                ("shoulder_roll", "1 0 0", "0 0 0".into(), (-1.5, 1.5)),
                ("shoulder_yaw", "0 0 1", "0 0 -0.1".into(), (-2.5, 2.5)),
                ("elbow", "0 1 0", "0 0 -0.15".into(), (-1.0, 2.0)),
                ("wrist_roll", "1 0 0", "0 0 -0.15".into(), (-2.0, 2.0)),
                ("wrist_pitch", "0 1 0", "0 0 0".into(), (-1.5, 1.5)),
                ("wrist_yaw", "0 0 1", "0 0 -0.05".into(), (-1.5, 1.5)),
            ];
            let mut parent = "torso_link".to_string();
            for (name, axis, xyz, lim) in chain {
                let child = format!("{side}_{name}_link");
                joint(
                    &format!("{side}_{name}_joint"),
                    "revolute",
                    &parent,
                    &child,
                    &xyz,
                    "0 0 0",
                    axis,
                    lim,
                );
                parent = child;
            }
            // Dex1 base with x (approach axis) pointing down along the hanging arm
            joint(
                &format!("{side}_dex1_base_joint"),
                "fixed",
                &parent,
                &format!("{side}_dex1_base_link"),
                "0 0 -0.03",
                "0 1.5707963267948966 0",
                "1 0 0",
                (0.0, 0.0),
            );
        }
        s.push_str("</robot>");
        s
    }

    const LEFT: [&str; 7] = [
        "left_shoulder_pitch_joint",
        "left_shoulder_roll_joint",
        "left_shoulder_yaw_joint",
        "left_elbow_joint",
        "left_wrist_roll_joint",
        "left_wrist_pitch_joint",
        "left_wrist_yaw_joint",
    ];

    fn setup() -> (Kinematics, Arm) {
        let k = Kinematics::from_urdf(&test_urdf()).unwrap();
        let tcp = Pose {
            p: [0.1, 0.0, 0.0],
            r: EYE,
        };
        let arm = k.arm(LEFT, "left_dex1_base_link", tcp).unwrap();
        (k, arm)
    }

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        norm(sub(a, b)) < tol
    }

    #[test]
    fn forward_kinematics_of_the_straight_arm() {
        let (k, arm) = setup();
        let mut q = vec![0.0; k.joint_count()];
        q[k.joint("LZ_mt_Joint").unwrap()] = 0.05;
        q[k.joint("LZ_it_Joint").unwrap()] = 0.05;
        let tcp = k.tcp(&arm, &k.forward(&q));
        // base 0.5 + lift 0.1 + 0.1 + 0.3 + 0.2 - 0.1 - 0.15 - 0.15 - 0.05 - 0.03 - 0.1 (TCP along -z)
        assert!(close(tcp.p, [0.0, 0.15, 0.62], 1e-9), "{:?}", tcp.p);
        // the TCP x axis (approach) points down
        assert!(close(
            [tcp.r[0][0], tcp.r[1][0], tcp.r[2][0]],
            [0.0, 0.0, -1.0],
            1e-9
        ));
    }

    #[test]
    fn quaternions_round_trip() {
        for q in [
            [0.0, 0.031, 0.0, 0.9995],
            [0.0, 0.574, 0.0, 0.819],
            [0.3, -0.2, 0.5, 0.787],
        ] {
            let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
            let back = Pose::from_xyzw([0.0; 3], q).quat_xyzw();
            for i in 0..4 {
                assert!((back[i] - q[i] / n).abs() < 1e-9, "{q:?} -> {back:?}");
            }
        }
    }

    #[test]
    fn interpolation_follows_the_line_and_one_rotation_axis() {
        let a = Pose {
            p: [0.0, 0.0, 0.0],
            r: EYE,
        };
        let b = Pose {
            p: [0.2, -0.1, 0.4],
            r: axis_angle([0.0, 1.0, 0.0], 1.2),
        };
        let mid = a.interpolate(&b, 0.25);
        assert!(close(mid.p, [0.05, -0.025, 0.1], 1e-12));
        let (_, rot) = mid.error_to(&Pose {
            p: mid.p,
            r: axis_angle([0.0, 1.0, 0.0], 0.3),
        });
        assert!(rot < 1e-12);
        assert_eq!(a.interpolate(&b, 1.0).error_to(&b).0, 0.0);
    }

    #[test]
    fn rotation_log_handles_small_and_half_turns() {
        let a = [0.0, 0.6, 0.8];
        for angle in [0.0, 1e-7, 0.3, 2.0, PI - 1e-8, PI] {
            let v = rot_log(&axis_angle(a, angle));
            assert!((norm(v) - angle).abs() < 1e-6, "{angle}: {v:?}");
        }
    }

    #[test]
    fn ik_reaches_poses_of_known_joint_values_within_the_limits() {
        let (k, arm) = setup();
        let q0 = vec![0.0; k.joint_count()];
        let cases: [[f64; 7]; 4] = [
            [-0.5, 0.3, 0.2, 1.0, 0.1, -0.3, 0.2],
            [-1.2, 0.1, -0.4, 1.5, 0.5, 0.4, -0.6],
            [0.4, 0.6, 0.9, 0.4, -0.8, 0.9, 0.3],
            [-0.9, -0.3, 0.0, 1.8, 0.0, 0.0, 0.0],
        ];
        for truth in cases {
            let mut q = q0.clone();
            for j in 0..7 {
                q[arm.joints[j]] = truth[j];
            }
            let target = k.tcp(&arm, &k.forward(&q));
            let sol = k
                .ik(&arm, &q0, &target, 0.05)
                .unwrap_or_else(|e| panic!("{truth:?}: {e:?}"));
            for j in 0..7 {
                assert!(
                    sol[j] >= arm.lower[j] + 0.05 - 1e-12 && sol[j] <= arm.upper[j] - 0.05 + 1e-12
                );
                q[arm.joints[j]] = sol[j];
            }
            let (pos, rot) = k.tcp(&arm, &k.forward(&q)).error_to(&target);
            assert!(pos < 1e-3 && rot < 0.01, "{truth:?}: {pos} m {rot} rad");
        }
    }

    #[test]
    fn ik_refuses_a_pose_out_of_reach() {
        let (k, arm) = setup();
        let q = vec![0.0; k.joint_count()];
        let target = Pose {
            p: [1.5, 0.15, 0.9],
            r: EYE,
        };
        let err = k.ik(&arm, &q, &target, 0.05).unwrap_err();
        assert!(err.pos_mm > 500.0, "{err:?}");
    }

    #[test]
    fn ik_respects_the_margin_when_the_goal_needs_a_joint_at_its_limit() {
        let (k, arm) = setup();
        let mut q = vec![0.0; k.joint_count()];
        let elbow = arm.joints[3];
        q[elbow] = arm.upper[3]; // 2.0: only reachable with the elbow at its limit
        let target = k.tcp(&arm, &k.forward(&q));
        let q0 = vec![0.0; k.joint_count()];
        if let Ok(sol) = k.ik(&arm, &q0, &target, 0.05) {
            assert!(sol[3] <= arm.upper[3] - 0.05 + 1e-12);
        }
    }

    #[test]
    fn gravity_torque_of_a_horizontal_arm() {
        let (k, arm) = setup();
        let mut q = vec![0.0; k.joint_count()];
        let hanging = k.gravity(&k.forward(&q), &arm.joints);
        assert!(hanging.iter().all(|t| t.abs() < 1e-9), "{hanging:?}");
        // shoulder pitch -90 deg about y: the arm points forward (+x); its seven 1 kg links hang off the shoulder
        q[arm.joints[0]] = -PI / 2.0;
        let t = k.gravity(&k.forward(&q), &arm.joints);
        // link COMs 0.05 m before each joint origin along the arm: 0.05, 0.05, 0.15, 0.30, 0.45, 0.45, 0.50
        let lever: f64 = [0.05, 0.05, 0.15, 0.30, 0.45, 0.45, 0.50].iter().sum();
        // gravity pulls the arm down = positive rotation about +y; the joint must push back
        assert!((t[0] - -9.81 * lever).abs() < 1e-9, "{t:?}");
        assert!(t[1].abs() < 1e-9);
    }
}
