//! `--objects vision`: a robot whose `find` and `locate` use its cameras and an object detector instead of the
//! simulator's object positions. Everything else goes to the robot underneath.

use std::time::Duration;

use serde_json::{Value, json};

use crate::Error;
use crate::driver::{Capabilities, Driver, Observation, parse_field};
use crate::pack::g1d_supermarket::skills::half_height;
use crate::robot::{GoalState, SceneObject};
use crate::vision::{self, Detector, Query, Snapshot};

pub struct Seeing<R, D> {
    robot: R,
    caps: Capabilities,
    detector: D,
    /// Objects found by an example image instead of their name.
    examples: Vec<(String, Vec<u8>)>,
}

impl<R: Driver, D: Detector> Seeing<R, D> {
    pub fn new(robot: R, detector: D, examples: Vec<(String, Vec<u8>)>) -> Self {
        let mut caps = robot.capabilities().clone();
        for obs in ["find", "locate"] {
            if !caps.supports_observation(obs) {
                caps.observations.push(obs.into());
            }
        }
        Self {
            robot,
            caps,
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

impl<R: Driver, D: Detector> Driver for Seeing<R, D> {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        self.robot.start(command, args).await
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        self.robot.goal(id, wait).await
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        self.robot.cancel_goal(id).await
    }

    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        if what == "find" {
            let query: String = parse_field(&args, "find", "query")?;
            let snap = self
                .robot
                .observe("snap", json!({ "camera": "head" }))
                .await?
                .into_snapshot()?;
            let half = half_height(&query);
            let objs: Vec<SceneObject> = self
                .seen_by_head(&query, &snap)
                .await?
                .into_iter()
                .enumerate()
                .map(|(i, c)| SceneObject {
                    name: format!("{query}_seen_{i}"),
                    pos_base: [c[0], c[1], c[2] - half].map(|v| (v * 1e4).round() / 1e4),
                })
                .collect();
            return Ok(Observation::Json(serde_json::to_value(objs).map_err(
                |e| Error::new(format!("find: serialize objects: {e}")),
            )?));
        }
        self.robot.observe(what, args).await
    }

    async fn alive(&self) -> Result<(), Error> {
        self.robot.alive().await
    }

    async fn recover(&self) -> Result<(), Error> {
        self.robot.recover().await
    }

    async fn fault(&self) -> Error {
        self.robot.fault().await
    }

    /// One head picture: the nearest object the stereo pair sees. Several wrist pictures: their views intersected.
    async fn locate(&self, object: &str, snaps: &[Snapshot]) -> Result<[f64; 3], Error> {
        match snaps {
            [head] if head.views.len() == 2 => Ok(self.seen_by_head(object, head).await?[0]),
            _ => vision::locate_views(&self.detector, snaps, &self.query(object)).await,
        }
    }
}
