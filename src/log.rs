//! Session events, one JSON object per line, with `t` in seconds since start.

use std::fs::File;
use std::io::Write;
use std::path::Path;
use std::sync::Mutex;
use std::time::Instant;

use serde_json::{Value, json};

use crate::robot::clip;

pub struct Log {
    start: Instant,
    file: Option<Mutex<File>>,
}

impl Log {
    pub fn create(path: &Path) -> std::io::Result<Log> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        Ok(Log {
            start: Instant::now(),
            file: Some(Mutex::new(File::create(path)?)),
        })
    }

    pub fn t(&self) -> f64 {
        self.at(Instant::now())
    }

    /// `when` on this log's clock, in seconds since start.
    pub fn at(&self, when: Instant) -> f64 {
        (when.saturating_duration_since(self.start).as_secs_f64() * 1000.0).round() / 1000.0
    }

    pub fn event(&self, kind: &str, data: Value) {
        let t = self.t();
        let mut line = json!({"t": t, "kind": kind});
        if let (Some(line), Some(data)) = (line.as_object_mut(), data.as_object()) {
            line.extend(data.clone());
        }
        if let Some(file) = &self.file {
            let _ = writeln!(file.lock().unwrap(), "{line}");
        }
        println!("[{t:8.3}] {kind:<9} {}", clip(&data.to_string(), 220));
    }
}
