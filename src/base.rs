//! The mobile base: limits, and the control law both backends use to drive one leg (a turn in place, or a
//! straight line) from odometry. Simulation only; there is no obstacle detection.

use std::f64::consts::{FRAC_PI_2, PI};

use serde_json::{Value, json};

/// Speed limits [m/s, rad/s].
pub const MAX_LIN: f64 = 0.1;
pub const MAX_ANG: f64 = 0.3;
/// Size limits of one drive [m, rad].
pub const MAX_FORWARD: f64 = 0.5;
pub const MAX_TURN: f64 = FRAC_PI_2;
/// A leg has arrived within these [m, rad].
pub const POS_TOL: f64 = 0.015;
pub const YAW_TOL: f64 = 0.02;
/// Longest single velocity command [s of robot time]: if efferent stops, the base goes at most this much further.
pub const MAX_SEGMENT_S: f64 = 0.5;
const MIN_SEGMENT_S: f64 = 0.05;
/// Measured response of the G1-D base (real robot sysid, same in the simulator): delay [s], braking [m/s², rad/s²].
const LIN_DELAY: f64 = 0.14;
const LIN_DECEL: f64 = 1.2;
const ANG_DELAY: f64 = 0.1;
const ANG_DECEL: f64 = 4.0;
/// Speed per remaining distance [1/s], and the slowest command worth sending.
const GAIN: f64 = 2.0;
const MIN_LIN: f64 = 0.03;
const MIN_ANG: f64 = 0.1;
/// Below these the base counts as still [m/s, rad/s].
const STILL_LIN: f64 = 0.01;
const STILL_ANG: f64 = 0.03;
/// Blocked: over the last few segments it moved less than this share of what was commanded.
const STALL_SEGMENTS: usize = 3;
// Little margin on the launcher backend: each segment starts from rest, so with the 0.14 s delay and 0.35 m/s²
// acceleration a 0.5 s segment covers only about 43% of what it commands (55% measured on average in simulation).
const STALL_SHARE: f64 = 0.4;
const STALL_MIN_LIN: f64 = 0.03;
const STALL_MIN_ANG: f64 = 0.09;
/// A leg that needs more segments than this has failed.
pub const MAX_SEGMENTS: usize = 60;

/// Odometry: pose in the odom frame and the measured velocities.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Odom {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub lin: f64,
    pub ang: f64,
}

impl Odom {
    /// The launcher's `base` block: {x, y, yaw, lin, ang, ...}.
    pub fn from_json(v: &Value) -> Option<Odom> {
        let f = |k: &str| v[k].as_f64();
        Some(Odom {
            x: f("x")?,
            y: f("y")?,
            yaw: f("yaw")?,
            lin: f("lin")?,
            ang: f("ang")?,
        })
    }
}

/// Why a drive is refused before anything moves.
pub fn check(forward_m: f64, turn_rad: f64) -> Result<(), String> {
    if !forward_m.is_finite() || forward_m.abs() > MAX_FORWARD {
        return Err(format!("forward {forward_m} m is outside ±{MAX_FORWARD} m"));
    }
    if !turn_rad.is_finite() || turn_rad.abs() > MAX_TURN + 1e-9 {
        return Err(format!("turn {turn_rad} rad is outside ±{MAX_TURN:.4} rad"));
    }
    Ok(())
}

/// One part of a drive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Leg {
    /// Turn in place to this odom-frame heading.
    Turn { yaw: f64 },
    /// Go straight from `from` along its heading for `dist` metres (negative: backwards).
    Line { from: Odom, dist: f64 },
}

/// What to send next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cmd {
    /// Within tolerance and still: the leg is done.
    Arrived,
    /// Let the base coast; ask again.
    Wait,
    /// Command (lin, ang) for `secs` of robot time.
    Go { lin: f64, ang: f64, secs: f64 },
}

impl Leg {
    /// The legs of `drive(forward, turn)`: turn first, then go straight. Zero parts are left out.
    pub fn plan(start: Odom, forward_m: f64, turn_rad: f64) -> Vec<Leg> {
        let mut legs = Vec::new();
        let yaw = wrap(start.yaw + turn_rad);
        if turn_rad.abs() >= YAW_TOL {
            legs.push(Leg::Turn { yaw });
        }
        if forward_m.abs() >= POS_TOL {
            legs.push(Leg::Line {
                from: Odom { yaw, ..start },
                dist: forward_m,
            });
        }
        legs
    }

    /// The line legs take their start from where the turn ended.
    pub fn restart(self, at: Odom) -> Leg {
        match self {
            Leg::Line { from, dist } => Leg::Line {
                from: Odom {
                    x: at.x,
                    y: at.y,
                    ..from
                },
                dist,
            },
            turn => turn,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Leg::Turn { .. } => "turn",
            Leg::Line { .. } => "forward",
        }
    }

    /// Signed distance left [m or rad].
    pub fn remaining(self, at: Odom) -> f64 {
        match self {
            Leg::Turn { yaw } => wrap(yaw - at.yaw),
            Leg::Line { from, dist } => {
                let along = (at.x - from.x) * from.yaw.cos() + (at.y - from.y) * from.yaw.sin();
                dist - along
            }
        }
    }

    /// How far the leg moved between two readings [m or rad, unsigned].
    pub fn moved(self, a: Odom, b: Odom) -> f64 {
        match self {
            Leg::Turn { .. } => wrap(b.yaw - a.yaw).abs(),
            Leg::Line { .. } => (b.x - a.x).hypot(b.y - a.y),
        }
    }

    /// The next command. Aims at where the base will stop if told to stop now (delay plus braking), so it slows
    /// down near the goal instead of relying on the brake.
    pub fn command(self, at: Odom) -> Cmd {
        let (v, delay, decel, max, min, tol, still) = match self {
            Leg::Turn { .. } => (
                at.ang, ANG_DELAY, ANG_DECEL, MAX_ANG, MIN_ANG, YAW_TOL, STILL_ANG,
            ),
            Leg::Line { from, .. } => {
                let v = at.lin * (at.yaw - from.yaw).cos();
                (
                    v, LIN_DELAY, LIN_DECEL, MAX_LIN, MIN_LIN, POS_TOL, STILL_LIN,
                )
            }
        };
        let left = self.remaining(at);
        let ahead = left - (v * delay + v * v.abs() / (2.0 * decel));
        if ahead.abs() < tol {
            return if left.abs() < tol && v.abs() < still {
                Cmd::Arrived
            } else {
                Cmd::Wait
            };
        }
        let speed = (GAIN * ahead.abs()).clamp(min, max);
        let secs = (ahead.abs() / speed).clamp(MIN_SEGMENT_S, MAX_SEGMENT_S);
        let speed = speed.copysign(ahead);
        match self {
            Leg::Turn { .. } => Cmd::Go {
                lin: 0.0,
                ang: speed,
                secs,
            },
            Leg::Line { .. } => Cmd::Go {
                lin: speed,
                ang: 0.0,
                secs,
            },
        }
    }
}

/// Watches the last segments of a leg: blocked when the base moved much less than commanded.
#[derive(Default)]
pub struct Stall {
    /// (commanded distance, odometry when the segment started)
    segments: Vec<(f64, Odom)>,
}

impl Stall {
    pub fn sent(&mut self, cmd: Cmd, at: Odom) {
        if let Cmd::Go { lin, ang, secs } = cmd {
            self.push((lin.abs() + ang.abs()) * secs, at);
        }
    }

    /// A stretch of continuous driving: what was commanded over it, and the odometry when it began.
    pub fn push(&mut self, commanded: f64, at: Odom) {
        self.segments.push((commanded, at));
    }

    /// Some(why) when the leg is blocked.
    pub fn blocked(&self, leg: Leg, now: Odom) -> Option<String> {
        let n = self.segments.len();
        if n < STALL_SEGMENTS {
            return None;
        }
        let window = &self.segments[n - STALL_SEGMENTS..];
        let commanded: f64 = window.iter().map(|s| s.0).sum();
        let min = match leg {
            Leg::Turn { .. } => STALL_MIN_ANG,
            Leg::Line { .. } => STALL_MIN_LIN,
        };
        let moved = leg.moved(window[0].1, now);
        (commanded >= min && moved < STALL_SHARE * commanded).then(|| {
            format!(
                "blocked: moved {moved:.3} of {commanded:.3} commanded over the last {STALL_SEGMENTS} segments"
            )
        })
    }

    pub fn count(&self) -> usize {
        self.segments.len()
    }
}

/// What a finished drive reports.
pub fn report(start: Odom, end: Odom) -> Value {
    let r = |v: f64| (v * 1e4).round() / 1e4;
    json!({
        "moved_m": r((end.x - start.x).hypot(end.y - start.y)),
        "turned_rad": r(wrap(end.yaw - start.yaw)),
        "odom": [r(end.x), r(end.y), r(end.yaw)],
    })
}

/// An angle in (-π, π].
pub fn wrap(a: f64) -> f64 {
    let w = a.rem_euclid(2.0 * PI);
    if w > PI { w - 2.0 * PI } else { w }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64, yaw: f64) -> Odom {
        Odom {
            x,
            y,
            yaw,
            ..Odom::default()
        }
    }

    #[test]
    fn limits_refuse_big_or_bad_drives() {
        assert!(check(0.5, FRAC_PI_2).is_ok());
        assert!(check(-0.5, -FRAC_PI_2).is_ok());
        for (f, t) in [
            (0.51, 0.0),
            (-0.6, 0.0),
            (0.0, 1.6),
            (f64::NAN, 0.0),
            (0.0, f64::INFINITY),
        ] {
            assert!(check(f, t).is_err(), "{f} {t}");
        }
    }

    #[test]
    fn a_drive_turns_first_and_drops_empty_legs() {
        let start = at(1.0, 2.0, 3.0);
        let legs = Leg::plan(start, -0.2, 0.5);
        assert_eq!(legs.len(), 2);
        assert!(matches!(legs[0], Leg::Turn { yaw } if (yaw - wrap(3.5)).abs() < 1e-12));
        assert_eq!(Leg::plan(start, 0.0, 0.3).len(), 1);
        assert_eq!(Leg::plan(start, 0.1, 0.0)[0].name(), "forward");
        assert!(Leg::plan(start, 0.0, 0.0).is_empty());
    }

    #[test]
    fn speed_and_segment_length_stay_within_the_limits() {
        let leg = Leg::Line {
            from: at(0.0, 0.0, 0.0),
            dist: -0.5,
        };
        let Cmd::Go { lin, ang, secs } = leg.command(at(0.0, 0.0, 0.0)) else {
            panic!()
        };
        assert_eq!((lin, ang), (-MAX_LIN, 0.0));
        assert!(secs <= MAX_SEGMENT_S);
        let turn = Leg::Turn { yaw: -1.5 };
        let Cmd::Go { lin, ang, secs } = turn.command(at(0.0, 0.0, 0.0)) else {
            panic!()
        };
        assert_eq!((lin, ang), (0.0, -MAX_ANG));
        assert!(secs <= MAX_SEGMENT_S);
    }

    #[test]
    fn near_the_goal_it_slows_down_and_waits_for_the_coast() {
        let leg = Leg::Line {
            from: at(0.0, 0.0, 0.0),
            dist: 0.1,
        };
        let Cmd::Go { lin, secs, .. } = leg.command(at(0.07, 0.0, 0.0)) else {
            panic!()
        };
        assert!(lin < MAX_LIN && lin > 0.0, "{lin}");
        assert!(lin * secs <= 0.03 + 1e-9);
        // 2.5 cm short but still moving at 0.1 m/s: it will coast ~1.8 cm, so send nothing more.
        let moving = Odom {
            lin: 0.1,
            ..at(0.075, 0.0, 0.0)
        };
        assert_eq!(leg.command(moving), Cmd::Wait);
        assert_eq!(leg.command(at(0.09, 0.0, 0.0)), Cmd::Arrived);
        // Past the goal: back up.
        let Cmd::Go { lin, .. } = leg.command(at(0.13, 0.0, 0.0)) else {
            panic!()
        };
        assert!(lin < 0.0);
    }

    #[test]
    fn a_line_follows_its_start_heading() {
        let leg = Leg::Line {
            from: at(1.0, 1.0, FRAC_PI_2),
            dist: 0.2,
        };
        assert!((leg.remaining(at(1.0, 1.1, FRAC_PI_2)) - 0.1).abs() < 1e-9);
        let leg = leg.restart(at(2.0, 2.0, FRAC_PI_2));
        assert!((leg.remaining(at(2.0, 2.0, 0.0)) - 0.2).abs() < 1e-9);
    }

    #[test]
    fn turns_take_the_short_way_round() {
        let leg = Leg::Turn {
            yaw: wrap(PI - 0.1 + 0.3),
        };
        assert!((leg.remaining(at(0.0, 0.0, PI - 0.1)) - 0.3).abs() < 1e-9);
    }

    #[test]
    fn little_motion_for_what_was_commanded_is_a_stall() {
        let leg = Leg::Line {
            from: at(0.0, 0.0, 0.0),
            dist: -0.4,
        };
        let go = Cmd::Go {
            lin: -0.1,
            ang: 0.0,
            secs: 0.5,
        };
        let mut s = Stall::default();
        for i in 0..3 {
            s.sent(go, at(-0.04 * i as f64, 0.0, 0.0));
        }
        assert!(s.blocked(leg, at(-0.12, 0.0, 0.0)).is_none());
        let mut s = Stall::default();
        for _ in 0..3 {
            s.sent(go, at(0.0, 0.0, 0.0));
        }
        assert!(
            s.blocked(leg, at(-0.01, 0.0, 0.0))
                .unwrap()
                .starts_with("blocked")
        );
        // Tiny final corrections never count as a stall.
        let mut s = Stall::default();
        for _ in 0..5 {
            s.sent(
                Cmd::Go {
                    lin: 0.03,
                    ang: 0.0,
                    secs: 0.05,
                },
                at(0.0, 0.0, 0.0),
            );
        }
        assert!(s.blocked(leg, at(0.0, 0.0, 0.0)).is_none());
    }
}
