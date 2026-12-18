//! Session events, one JSON object per line, with `t` in seconds since start.

use std::fs::File;
use std::io::Write;
use std::path::Path;
use std::sync::{Mutex, mpsc};
use std::time::Instant;

use serde_json::{Value, json};

use crate::robot::clip;
use crate::serve::Wire;

enum Sink {
    Console(Mutex<File>),
    Stream(mpsc::SyncSender<Value>),
}

pub struct Log {
    start: Instant,
    sink: Sink,
    pub(crate) wire: Option<Wire>,
}

impl Log {
    fn file(path: &Path) -> std::io::Result<File> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        File::create(path)
    }

    pub fn create(path: &Path) -> std::io::Result<Log> {
        Ok(Log {
            start: Instant::now(),
            sink: Sink::Console(Mutex::new(Self::file(path)?)),
            wire: None,
        })
    }

    /// The join handle is waited on only after motion has stopped.
    pub fn streaming(path: &Path) -> std::io::Result<(Log, std::thread::JoinHandle<()>)> {
        let mut file = Self::file(path)?;
        let (tx, rx) = mpsc::sync_channel(256);
        let worker = std::thread::spawn(move || {
            for line in rx {
                if writeln!(file, "{line}").is_err() {
                    break;
                }
            }
        });
        Ok((
            Log {
                start: Instant::now(),
                sink: Sink::Stream(tx),
                wire: None,
            },
            worker,
        ))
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
        match &self.sink {
            Sink::Console(file) => {
                let _ = writeln!(file.lock().unwrap(), "{line}");
                println!("[{t:8.3}] {kind:<9} {}", clip(&data.to_string(), 220));
            }
            Sink::Stream(tx) => {
                if let Some(wire) = &self.wire {
                    wire.event(&line);
                }
                if tx.try_send(line).is_err()
                    && let Some(wire) = &self.wire
                {
                    wire.disconnect();
                }
            }
        }
    }
}
