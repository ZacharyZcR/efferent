//! `--objects vision`: a robot whose `find` and `locate` use its cameras and an object detector instead of the
//! simulator's object positions. Everything else goes to the robot underneath.

use std::time::Duration;

use serde_json::Value;

use crate::Error;
use crate::pack::g1d_supermarket::skills::half_height;
use crate::robot::{Arm, Camera, GoalState, Robot, SceneObject};
use crate::vision::{self, Detector, Query, Snapshot};

pub struct Seeing<R, D> {
    robot: R,
    detector: D,
    /// Objects found by an example image instead of their name.
    examples: Vec<(String, Vec<u8>)>,
}

impl<R: Robot, D: Detector> Seeing<R, D> {
    pub fn new(robot: R, detector: D, examples: Vec<(String, Vec<u8>)>) -> Self {
        Self {
            robot,
            detector,
            examples,
        }
    }

    fn query(&self, object: &str) -> Query {
        match self.examples.iter().find(|(name, _)| name == object) {
            Some((_, jpeg)) => Query::Example(jpeg.clone()),
            None => Query::Text(object.replace('_', " ")),
        }
    }

    /// Centres seen by the head camera now, nearest the robot first.
    async fn seen_by_head(&self, object: &str, snap: &Snapshot) -> Result<Vec<[f64; 3]>, Error> {
        let mut found = vision::locate_head(&self.detector, snap, &self.query(object)).await?;
        found.sort_by(|a, b| a[0].total_cmp(&b[0]));
        if found.is_empty() {
            return Err(Error::new(format!(
                "{object} is not visible from the head camera (an arm may be in the way)"
            )));
        }
        Ok(found)
    }
}

impl<R: Robot, D: Detector> Robot for Seeing<R, D> {
    async fn move_ee(&self, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<String, Error> {
        self.robot.move_ee(arm, pos, quat_xyzw).await
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        self.robot.goal(id, wait).await
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        self.robot.cancel_goal(id).await
    }

    async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
        self.robot.grip(arm, close).await
    }

    async fn drive(&self, forward_m: f64, turn_rad: f64) -> Result<String, Error> {
        self.robot.drive(forward_m, turn_rad).await
    }

    /// What the head camera sees now; nothing moves. Positions are bottom origins, as the simulator's.
    async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
        let snap = self.robot.snap(Camera::Head).await?;
        let half = half_height(query);
        Ok(self
            .seen_by_head(query, &snap)
            .await?
            .into_iter()
            .enumerate()
            .map(|(i, c)| SceneObject {
                name: format!("{query}_seen_{i}"),
                pos_base: [c[0], c[1], c[2] - half].map(|v| (v * 1e4).round() / 1e4),
            })
            .collect())
    }

    async fn state(&self) -> Result<Value, Error> {
        self.robot.state().await
    }

    async fn image(&self, camera: Camera) -> Result<Vec<u8>, Error> {
        self.robot.image(camera).await
    }

    async fn alive(&self) -> Result<(), Error> {
        self.robot.alive().await
    }

    async fn snap(&self, camera: Camera) -> Result<Snapshot, Error> {
        self.robot.snap(camera).await
    }

    fn sees(&self) -> bool {
        true
    }

    /// One head picture: the nearest object the stereo pair sees. Several wrist pictures: their views intersected.
    async fn locate(&self, object: &str, snaps: &[Snapshot]) -> Result<[f64; 3], Error> {
        match snaps {
            [head] if head.views.len() == 2 => Ok(self.seen_by_head(object, head).await?[0]),
            _ => vision::locate_views(&self.detector, snaps, &self.query(object)).await,
        }
    }
}
