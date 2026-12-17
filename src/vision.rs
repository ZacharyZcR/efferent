//! Finding objects with the robot's cameras: an object detector gives boxes, the camera geometry turns them into
//! points in the robot base frame.
//!
//! - Head (stereo, `find`): the box in the left eye; its middle part is matched in the right eye (normalised cross
//!   correlation, subpixel); the two rays meet on the visible surface, which is pushed back one radius along the
//!   view to the centre. The radius comes from the box size.
//! - Wrist (two views from two arm positions, `locate`): the box centres' rays are intersected.
//!
//! The geometry (intrinsics, lens distortion, camera poses in the base frame) comes with each [`Snapshot`]: from the
//! robot's calibration file and its kinematics, never from the simulator's object positions.

use std::future::Future;
use std::path::Path;
use std::process::Stdio;
use std::sync::Mutex;
use std::time::Duration;

use serde_json::{Value, json};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader, Lines};
use tokio::process::{Child, ChildStdin, ChildStdout, Command};

use crate::Error;
use crate::kin::Pose;

type Vec3 = [f64; 3];

/// One camera view: a pinhole with OpenCV's radial-tangential distortion, and where it is.
#[derive(Clone, Debug)]
pub struct View {
    /// fx, fy, cx, cy [px]
    pub k: [f64; 4],
    /// k1, k2, p1, p2, k3, k4, k5, k6 (OpenCV's rational model; k4..k6 zero for the plain polynomial)
    pub dist: [f64; 8],
    /// The optical frame (x right, y down, z forward) in the robot base frame.
    pub pose: Pose,
    /// Where this view starts in the image (side-by-side stereo) and its size.
    pub x_offset: usize,
    pub width: usize,
    pub height: usize,
}

/// One JPEG frame and the geometry of the views in it (left to right).
#[derive(Clone, Debug)]
pub struct Snapshot {
    pub jpeg: Vec<u8>,
    pub views: Vec<View>,
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn mat_vec(r: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    [dot(r[0], v), dot(r[1], v), dot(r[2], v)]
}

fn unit(v: Vec3) -> Vec3 {
    let n = dot(v, v).sqrt();
    [v[0] / n, v[1] / n, v[2] / n]
}

impl View {
    fn distort(&self, x: f64, y: f64) -> (f64, f64) {
        let [k1, k2, p1, p2, k3, k4, k5, k6] = self.dist;
        let r2 = x * x + y * y;
        let radial =
            (1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1.0 + r2 * (k4 + r2 * (k5 + r2 * k6)));
        (
            x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
            y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
        )
    }

    /// Pixel (in this view) of a base-frame point.
    pub fn project(&self, p: Vec3) -> [f64; 2] {
        let r = &self.pose.r;
        let d = sub(p, self.pose.p);
        // camera frame = R^T (p - t)
        let c = [0, 1, 2].map(|j| r[0][j] * d[0] + r[1][j] * d[1] + r[2][j] * d[2]);
        let (x, y) = self.distort(c[0] / c[2], c[1] / c[2]);
        let [fx, fy, cx, cy] = self.k;
        [fx * x + cx, fy * y + cy]
    }

    /// The ray through a pixel of this view: origin and unit direction in the base frame.
    pub fn ray(&self, uv: [f64; 2]) -> (Vec3, Vec3) {
        let [fx, fy, cx, cy] = self.k;
        let (xd, yd) = ((uv[0] - cx) / fx, (uv[1] - cy) / fy);
        // invert the distortion by fixed-point iteration (as OpenCV's undistortPoints)
        let (mut x, mut y) = (xd, yd);
        for _ in 0..20 {
            let (dx, dy) = self.distort(x, y);
            x += xd - dx;
            y += yd - dy;
        }
        (self.pose.p, unit(mat_vec(&self.pose.r, [x, y, 1.0])))
    }
}

/// The point nearest to all rays (in front of every ray origin), and twice the largest distance from it to a ray.
pub fn triangulate(rays: &[(Vec3, Vec3)]) -> Result<(Vec3, f64), Error> {
    if rays
        .iter()
        .any(|(o, d)| !o.iter().chain(d).all(|v| v.is_finite()))
    {
        return Err(Error::new("a ray is not finite"));
    }
    let mut a = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for (o, d) in rays {
        for i in 0..3 {
            for j in 0..3 {
                let m = if i == j { 1.0 } else { 0.0 } - d[i] * d[j];
                a[i][j] += m;
                b[i] += m * o[j];
            }
        }
    }
    let p = solve3(a, b).ok_or_else(|| Error::new("the rays are parallel"))?;
    let mut gap = 0.0_f64;
    for (o, d) in rays {
        let v = sub(p, *o);
        let along = dot(v, *d);
        if !along.is_finite() || along <= 0.0 {
            return Err(Error::new("the rays meet behind a camera"));
        }
        gap = gap.max((dot(v, v) - along * along).max(0.0).sqrt());
    }
    Ok((p, 2.0 * gap))
}

fn solve3(a: [[f64; 3]; 3], b: Vec3) -> Option<Vec3> {
    let det = |m: &[[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(&a);
    if !d.is_finite() || d.abs() < 1e-9 {
        return None;
    }
    let out = [0, 1, 2].map(|c| {
        let mut m = a;
        for r in 0..3 {
            m[r][c] = b[r];
        }
        det(&m) / d
    });
    out.iter().all(|v| v.is_finite()).then_some(out)
}

/// An 8-bit image, one or three channels.
#[derive(Clone)]
pub struct Image {
    pub width: usize,
    pub height: usize,
    pub channels: usize,
    pub px: Vec<u8>,
}

impl Image {
    pub fn decode(jpeg: &[u8]) -> Result<Image, Error> {
        use zune_jpeg::JpegDecoder;
        use zune_jpeg::zune_core::bytestream::ZCursor;
        use zune_jpeg::zune_core::colorspace::ColorSpace;
        use zune_jpeg::zune_core::options::DecoderOptions;
        let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
        let mut d = JpegDecoder::new_with_options(ZCursor::new(jpeg), options);
        let px = d
            .decode()
            .map_err(|e| Error::new(format!("camera frame: {e:?}")))?;
        let (width, height) = d
            .dimensions()
            .ok_or_else(|| Error::new("camera frame: no size"))?;
        Ok(Image {
            width,
            height,
            channels: 3,
            px,
        })
    }

    /// Columns `x0 .. x0 + width`.
    pub fn crop(&self, x0: usize, width: usize) -> Image {
        let c = self.channels;
        let mut px = Vec::with_capacity(width * self.height * c);
        for row in self.px.chunks(self.width * c) {
            px.extend_from_slice(&row[x0 * c..(x0 + width) * c]);
        }
        Image {
            width,
            height: self.height,
            channels: c,
            px,
        }
    }

    pub fn gray(&self) -> Image {
        let px = self
            .px
            .chunks(self.channels)
            .map(|p| match p {
                [r, g, b] => ((77 * *r as u32 + 150 * *g as u32 + 29 * *b as u32) >> 8) as u8,
                [v, ..] => *v,
                [] => 0,
            })
            .collect();
        Image {
            channels: 1,
            px,
            ..*self
        }
    }

    fn at(&self, x: usize, y: usize) -> f64 {
        self.px[y * self.width + x] as f64
    }
}

/// Where the patch `rect` (x, y, w, h) of `left` is in `right`, searched `dx` to the left, `dx_right` to the right
/// and `dy` up and down: the top-left corner at subpixel precision, and the correlation there.
pub fn ncc_match(
    left: &Image,
    right: &Image,
    rect: [usize; 4],
    dx: usize,
    dx_right: usize,
    dy: usize,
) -> Option<([f64; 2], f64)> {
    let [x, y, w, h] = rect;
    if w < 3
        || h < 3
        || x.saturating_add(w) > left.width
        || y.saturating_add(h) > left.height
        || w > right.width
        || h > right.height
    {
        return None;
    }
    let n = (w * h) as f64;
    let tpl: Vec<f64> = (0..h)
        .flat_map(|j| (0..w).map(move |i| (i, j)))
        .map(|(i, j)| left.at(x + i, y + j))
        .collect();
    let mean = tpl.iter().sum::<f64>() / n;
    let tpl: Vec<f64> = tpl.iter().map(|v| v - mean).collect();
    let tnorm = tpl.iter().map(|v| v * v).sum::<f64>().sqrt();
    if tnorm < 1e-6 {
        return None;
    }
    let xs = x.saturating_sub(dx)..=(x + dx_right).min(right.width - w);
    let ys = y.saturating_sub(dy)..=(y + dy).min(right.height - h);
    if xs.is_empty() || ys.is_empty() {
        return None;
    }
    let score = |sx: usize, sy: usize| {
        let mut sum = 0.0;
        let mut sum2 = 0.0;
        let mut cross = 0.0;
        for j in 0..h {
            for i in 0..w {
                let v = right.at(sx + i, sy + j);
                sum += v;
                sum2 += v * v;
                cross += v * tpl[j * w + i];
            }
        }
        let var = (sum2 - sum * sum / n).max(0.0).sqrt();
        if var < 1e-6 {
            -1.0
        } else {
            cross / (var * tnorm)
        }
    };
    let mut best = (f64::MIN, 0, 0);
    for sy in ys.clone() {
        for sx in xs.clone() {
            let s = score(sx, sy);
            if s > best.0 {
                best = (s, sx, sy);
            }
        }
    }
    let (s, bx, by) = best;
    // parabola through the neighbours
    let refine = |at: usize, lo: usize, hi: usize, f: &dyn Fn(usize) -> f64| {
        if at <= lo || at >= hi {
            return at as f64;
        }
        let (a, b, c) = (f(at - 1), s, f(at + 1));
        let den = a - 2.0 * b + c;
        if den.abs() < 1e-12 {
            at as f64
        } else {
            at as f64 + 0.5 * (a - c) / den
        }
    };
    let fx = refine(bx, *xs.start(), *xs.end(), &|v| score(v, by));
    let fy = refine(by, *ys.start(), *ys.end(), &|v| score(bx, v));
    Some(([fx, fy], s))
}

/// A box in pixels, with its label and score.
#[derive(Clone, Debug, PartialEq)]
pub struct Detection {
    pub label: String,
    pub score: f64,
    /// x1, y1, x2, y2
    pub b: [f64; 4],
}

impl Detection {
    fn centre(&self) -> [f64; 2] {
        [(self.b[0] + self.b[2]) / 2.0, (self.b[1] + self.b[3]) / 2.0]
    }

    fn area(&self) -> f64 {
        (self.b[2] - self.b[0]) * (self.b[3] - self.b[1])
    }
}

/// What to look for: a name, or an example image (JPEG) of the object.
#[derive(Clone, Debug)]
pub enum Query {
    Text(String),
    Example(Vec<u8>),
}

impl Query {
    /// The lowest score that counts as found: example queries score near 1 on the object and high on look-alikes.
    fn min_score(&self) -> f64 {
        match self {
            Query::Text(_) => 0.5,
            Query::Example(_) => 0.9,
        }
    }
}

/// Finds boxes in an image.
pub trait Detector: Send + Sync + 'static {
    fn detect(
        &self,
        image: &Image,
        query: &Query,
    ) -> impl Future<Output = Result<Vec<Detection>, Error>> + Send;
}

/// Boxes worth using, best first: at least the query's score. Among boxes within 0.05 of the best, the largest
/// first (an example query also scores parts of the object high).
fn found(mut boxes: Vec<Detection>, query: &Query) -> Vec<Detection> {
    boxes.retain(|d| d.score >= query.min_score() && d.score.is_finite());
    boxes.sort_by(|a, b| b.score.total_cmp(&a.score));
    if let Some(top) = boxes.first().map(|d| d.score) {
        let (mut near, rest): (Vec<_>, Vec<_>) =
            boxes.into_iter().partition(|d| d.score >= top - 0.05);
        near.sort_by(|a, b| b.area().total_cmp(&a.area()));
        // drop boxes inside a kept one (parts of the same object)
        let mut kept: Vec<Detection> = Vec::new();
        for d in near.into_iter().chain(rest) {
            let c = d.centre();
            if !kept
                .iter()
                .any(|k| k.b[0] <= c[0] && c[0] <= k.b[2] && k.b[1] <= c[1] && c[1] <= k.b[3])
            {
                kept.push(d);
            }
        }
        return kept;
    }
    boxes
}

fn crop_view(image: &Image, view: &View) -> Result<Image, Error> {
    if view.width == 0 || view.x_offset.saturating_add(view.width) > image.width {
        return Err(Error::new("camera view does not fit in the image"));
    }
    Ok(image.crop(view.x_offset, view.width))
}

/// Centres (base frame) of the objects the head camera sees, nearest the robot first.
pub async fn locate_head<D: Detector>(
    detector: &D,
    snap: &Snapshot,
    query: &Query,
) -> Result<Vec<Vec3>, Error> {
    let [left, right] = snap.views.as_slice() else {
        return Err(Error::new("the head camera gives no stereo pair"));
    };
    let image = Image::decode(&snap.jpeg)?;
    let (l, r) = (crop_view(&image, left)?, crop_view(&image, right)?);
    let boxes = found(detector.detect(&l, query).await?, query);
    let (gl, gr) = (l.gray(), r.gray());
    let mut out = Vec::new();
    for d in boxes {
        let (w, h) = (d.b[2] - d.b[0], d.b[3] - d.b[1]);
        // the middle of the box: the object's surface, not the background around it
        let rect = [d.b[0] + 0.2 * w, d.b[1] + 0.2 * h, 0.6 * w, 0.6 * h]
            .map(|v| v.round().max(0.0) as usize);
        let Some((at, score)) = ncc_match(&gl, &gr, rect, 100, 5, 8) else {
            continue;
        };
        if score < 0.7 {
            continue;
        }
        let half = [rect[2] as f64 / 2.0, rect[3] as f64 / 2.0];
        let pl = [rect[0] as f64 + half[0], rect[1] as f64 + half[1]];
        let pr = [at[0] + half[0], at[1] + half[1]];
        let rays = [left.ray(pl), right.ray(pr)];
        let Ok((surface, gap)) = triangulate(&rays) else {
            continue;
        };
        if gap > 0.01 {
            continue;
        }
        let depth = dot(sub(surface, left.pose.p), sub(surface, left.pose.p)).sqrt();
        let radius = 0.25 * (w + h) * depth / left.k[0];
        let view = unit([0, 1, 2].map(|i| rays[0].1[i] + rays[1].1[i]));
        out.push([0, 1, 2].map(|i| surface[i] + radius * view[i]));
    }
    Ok(out)
}

/// The centre of the object seen in each of `snaps` (one view each, at least two positions): the best box's
/// centre ray in each, intersected. The rays must meet within 5 mm.
pub async fn locate_views<D: Detector>(
    detector: &D,
    snaps: &[Snapshot],
    query: &Query,
) -> Result<Vec3, Error> {
    if snaps.len() < 2 {
        return Err(Error::new("locate needs two views"));
    }
    let mut rays = Vec::new();
    for s in snaps {
        let view = s
            .views
            .first()
            .ok_or_else(|| Error::new("a snapshot without a view"))?;
        let image = crop_view(&Image::decode(&s.jpeg)?, view)?;
        let best = found(detector.detect(&image, query).await?, query)
            .into_iter()
            .next()
            .ok_or_else(|| Error::new("not visible from the wrist camera"))?;
        rays.push(view.ray(best.centre()));
    }
    let (p, gap) = triangulate(&rays)?;
    if gap > 0.005 {
        return Err(Error::new(format!(
            "the views disagree by {:.0} mm: not the same object?",
            gap * 1000.0
        )));
    }
    Ok(p)
}

/// The detector as a child process speaking JSON lines (tools/detector/owlv2.py): started by `sh -c <command>`,
/// one request at a time. A request that takes longer than `timeout` fails; the process is then not used again.
/// A request may be dropped half way (its pick was stopped): each request carries an id that the answer echoes,
/// so the answer to a dropped request is skipped, never taken for a later one.
pub struct ProcessDetector {
    io: tokio::sync::Mutex<Option<Pipe>>,
    child: Mutex<Option<Child>>,
    timeout: Duration,
}

struct Pipe {
    stdin: ChildStdin,
    lines: Lines<BufReader<ChildStdout>>,
    /// The id of the last request sent.
    sent: u64,
    /// A request was dropped while being written: its line is still open.
    torn: bool,
    /// Lines ended by us after a torn write: the detector answers each with an error without an id.
    garbled: u32,
}

impl Pipe {
    /// Send `request` as request `id` and read its answer, skipping the answers to dropped requests. Cancel-safe:
    /// dropped at any point, the next exchange still reads the right answer. Err: the pipe cannot be used again.
    async fn exchange(&mut self, id: u64, request: &str) -> Result<Value, String> {
        let io = |e: std::io::Error| e.to_string();
        if self.torn {
            self.stdin.write_all(b"\n").await.map_err(io)?;
            self.torn = false;
            self.garbled += 1;
        }
        self.torn = true;
        self.stdin.write_all(request.as_bytes()).await.map_err(io)?;
        self.stdin.write_all(b"\n").await.map_err(io)?;
        self.torn = false;
        self.stdin.flush().await.map_err(io)?;
        loop {
            // next_line is cancel-safe: a partly read line stays buffered
            let line = self
                .lines
                .next_line()
                .await
                .map_err(io)?
                .ok_or("the process ended")?;
            let answer: Value =
                serde_json::from_str(&line).map_err(|_| "an answer is not JSON".to_string())?;
            match answer["id"].as_u64() {
                Some(n) if n == id => return Ok(answer),
                Some(n) if n < id => {} // a dropped request's answer
                None if self.garbled > 0 && answer["error"].is_string() => self.garbled -= 1,
                _ => {
                    return Err(format!(
                        "an answer for another request: {}",
                        crate::robot::clip(&line, 80)
                    ));
                }
            }
        }
    }
}

impl ProcessDetector {
    /// Start the process and wait (up to `startup`) for its `{"ready": true}`.
    pub async fn start(command: &str, startup: Duration, timeout: Duration) -> Result<Self, Error> {
        let mut child = Command::new("sh")
            .arg("-c")
            .arg(command)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .kill_on_drop(true)
            .spawn()
            .map_err(|e| Error::new(format!("detector: cannot start: {e}")))?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| Error::new("detector: no stdin"))?;
        let mut lines = BufReader::new(
            child
                .stdout
                .take()
                .ok_or_else(|| Error::new("detector: no stdout"))?,
        )
        .lines();
        let first = tokio::time::timeout(startup, lines.next_line())
            .await
            .map_err(|_| {
                Error::new(format!(
                    "detector: not ready within {} s",
                    startup.as_secs()
                ))
            })?
            .map_err(|e| Error::new(format!("detector: {e}")))?
            .ok_or_else(|| Error::new("detector: the process ended before it was ready"))?;
        if serde_json::from_str::<Value>(&first)
            .ok()
            .and_then(|v| v["ready"].as_bool())
            != Some(true)
        {
            return Err(Error::new("detector: did not report ready"));
        }
        Ok(Self {
            io: tokio::sync::Mutex::new(Some(Pipe {
                stdin,
                lines,
                sent: 0,
                torn: false,
                garbled: 0,
            })),
            child: Mutex::new(Some(child)),
            timeout,
        })
    }

    async fn ask(&self, mut request: Value) -> Result<Value, Error> {
        let mut io = self.io.lock().await;
        let pipe = io
            .as_mut()
            .ok_or_else(|| Error::new("detector: the process failed earlier"))?;
        pipe.sent += 1;
        let id = pipe.sent;
        request["id"] = json!(id);
        let answer =
            match tokio::time::timeout(self.timeout, pipe.exchange(id, &request.to_string())).await
            {
                Ok(Ok(answer)) => answer,
                Ok(Err(e)) => {
                    *io = None;
                    return Err(Error::new(format!("detector: {e}")));
                }
                Err(_) => {
                    // a process that hangs is not asked again
                    *io = None;
                    if let Some(mut c) = self.child.lock().unwrap_or_else(|e| e.into_inner()).take()
                    {
                        let _ = c.start_kill();
                    }
                    return Err(Error::new(format!(
                        "detector: no answer within {} s",
                        self.timeout.as_secs()
                    )));
                }
            };
        if let Some(e) = answer["error"].as_str() {
            return Err(Error::new(format!(
                "detector: {}",
                crate::robot::clip(e, 200)
            )));
        }
        Ok(answer)
    }
}

impl Detector for ProcessDetector {
    async fn detect(&self, image: &Image, query: &Query) -> Result<Vec<Detection>, Error> {
        let mut request = json!({
            "rgb": crate::session::base64(&image.px), "width": image.width, "height": image.height,
        });
        match query {
            Query::Text(t) => request["text"] = json!([t]),
            Query::Example(jpeg) => request["example"] = json!(crate::session::base64(jpeg)),
        }
        let answer = self.ask(request).await?;
        let boxes = answer["boxes"]
            .as_array()
            .ok_or_else(|| Error::new("detector: the answer has no boxes"))?;
        Ok(boxes
            .iter()
            .filter_map(|b| {
                let v: Vec<f64> = b["box"]
                    .as_array()?
                    .iter()
                    .filter_map(Value::as_f64)
                    .collect();
                Some(Detection {
                    label: b["label"].as_str().unwrap_or("").to_string(),
                    score: b["score"].as_f64()?,
                    b: v.try_into().ok()?,
                })
            })
            .collect())
    }
}

/// `name=path.jpg` pairs: objects found by an example image instead of their name.
pub fn examples(specs: &[String]) -> Result<Vec<(String, Vec<u8>)>, Error> {
    specs
        .iter()
        .map(|s| {
            let (name, path) = s
                .split_once('=')
                .ok_or_else(|| Error::new("--example must be <object>=<image.jpg>"))?;
            let jpeg =
                std::fs::read(Path::new(path)).map_err(|e| Error::new(format!("{path}: {e}")))?;
            Ok((name.to_string(), jpeg))
        })
        .collect()
}

/// The camera calibration file (uniclib format, as Unitree's calibration writes it): intrinsics, the head stereo
/// extrinsic and the hand-eye mounts.
pub struct Calibration(Value);

/// Where a camera sits: a link of the URDF, the optical frame in that link, and its intrinsics.
#[derive(Clone, Debug)]
pub struct Mount {
    pub link: String,
    pub in_link: Pose,
    pub k: [f64; 4],
    pub dist: [f64; 8],
    pub width: usize,
    pub height: usize,
}

impl Calibration {
    pub fn parse(text: &str) -> Result<Self, Error> {
        let v: Value =
            serde_json::from_str(text).map_err(|e| Error::new(format!("calibration: {e}")))?;
        if v["format"] != "uniclib_calibration" {
            return Err(Error::new("calibration: not a uniclib_calibration file"));
        }
        Ok(Self(v))
    }

    fn intrinsics(&self, name: &str) -> Result<([f64; 4], [f64; 8], usize, usize), Error> {
        let c = &self.0["intrinsics"][name];
        let i = &c["intrinsic"];
        let f = |k: &str| {
            i[k].as_f64()
                .ok_or_else(|| Error::new(format!("calibration: {name}.{k} missing")))
        };
        if !c["camera_model"]
            .as_str()
            .is_some_and(|m| m.eq_ignore_ascii_case("pinhole"))
        {
            return Err(Error::new(format!(
                "calibration: {name} is not a pinhole camera"
            )));
        }
        let size = |k: &str| c["resolution"][k].as_u64().map(|v| v as usize).unwrap_or(0);
        Ok((
            [f("fx")?, f("fy")?, f("cx")?, f("cy")?],
            [
                f("k1")?,
                f("k2")?,
                f("p1")?,
                f("p2")?,
                f("k3")?,
                i["k4"].as_f64().unwrap_or(0.0),
                i["k5"].as_f64().unwrap_or(0.0),
                i["k6"].as_f64().unwrap_or(0.0),
            ],
            size("width"),
            size("height"),
        ))
    }

    fn matrix(v: &Value, what: &str) -> Result<Pose, Error> {
        let rows: Vec<Vec<f64>> = v
            .as_array()
            .map(|r| {
                r.iter()
                    .map(|row| {
                        row.as_array()
                            .map(|x| x.iter().filter_map(Value::as_f64).collect())
                            .unwrap_or_default()
                    })
                    .collect()
            })
            .unwrap_or_default();
        if rows.len() < 3 || rows.iter().take(3).any(|r| r.len() != 4) {
            return Err(Error::new(format!(
                "calibration: {what} is not a 4x4 matrix"
            )));
        }
        Ok(Pose {
            p: [rows[0][3], rows[1][3], rows[2][3]],
            r: [0, 1, 2].map(|i| [rows[i][0], rows[i][1], rows[i][2]]),
        })
    }

    /// The head stereo pair, left eye first.
    pub fn head(&self) -> Result<[Mount; 2], Error> {
        let h = &self.0["handeye"]["head"];
        let link = h["parent_link"]
            .as_str()
            .ok_or_else(|| Error::new("calibration: handeye.head has no parent_link"))?;
        let left_in_link = Self::matrix(&h["T_link_cam"], "handeye.head.T_link_cam")?;
        let cams = self.0["extrinsics"]["head_stereo"]["cameras"]
            .as_array()
            .ok_or_else(|| Error::new("calibration: no head_stereo extrinsic"))?;
        let right = cams
            .iter()
            .find(|c| c["name"] == "head_right")
            .ok_or_else(|| Error::new("calibration: no head_right in head_stereo"))?;
        // p_left = R(rvec) p_right + tvec [mm]
        let rvec: Vec<f64> = right["rvec"]
            .as_array()
            .map(|a| a.iter().filter_map(Value::as_f64).collect())
            .unwrap_or_default();
        let tvec: Vec<f64> = right["tvec"]
            .as_array()
            .map(|a| a.iter().filter_map(Value::as_f64).collect())
            .unwrap_or_default();
        let ([rx, ry, rz], [tx, ty, tz]) = match (rvec.as_slice(), tvec.as_slice()) {
            ([a, b, c], [d, e, f]) => ([*a, *b, *c], [*d, *e, *f]),
            _ => return Err(Error::new("calibration: head_right rvec / tvec")),
        };
        let right_in_left = Pose {
            p: [tx / 1000.0, ty / 1000.0, tz / 1000.0],
            r: rodrigues([rx, ry, rz]),
        };
        let mount = |name: &str, in_link: Pose| -> Result<Mount, Error> {
            let (k, dist, width, height) = self.intrinsics(name)?;
            Ok(Mount {
                link: link.to_string(),
                in_link,
                k,
                dist,
                width,
                height,
            })
        };
        Ok([
            mount("head_left", left_in_link)?,
            mount("head_right", left_in_link.mul(&right_in_left))?,
        ])
    }
}

impl Calibration {
    /// A wrist camera (`side`: "left" or "right"): the hand-eye result `handeye.<side>_arm` (the optical frame in
    /// its `reference_link`) and the intrinsics `<side>_wrist`.
    pub fn wrist(&self, side: &str) -> Result<Mount, Error> {
        let h = &self.0["handeye"][format!("{side}_arm")];
        let link = h["reference_link"].as_str().ok_or_else(|| {
            Error::new(format!(
                "calibration: handeye.{side}_arm has no reference_link"
            ))
        })?;
        let in_link = Self::matrix(
            &h["T_wrist_cam"],
            &format!("handeye.{side}_arm.T_wrist_cam"),
        )?;
        let (k, dist, width, height) = self.intrinsics(&format!("{side}_wrist"))?;
        Ok(Mount {
            link: link.to_string(),
            in_link,
            k,
            dist,
            width,
            height,
        })
    }
}

fn rodrigues(w: Vec3) -> [[f64; 3]; 3] {
    let t = dot(w, w).sqrt();
    if t < 1e-12 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let [x, y, z] = w.map(|v| v / t);
    let (s, c) = t.sin_cos();
    let v = 1.0 - c;
    [
        [c + x * x * v, x * y * v - z * s, x * z * v + y * s],
        [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
        [z * x * v - y * s, z * y * v + x * s, c + z * z * v],
    ]
}

impl Mount {
    /// The same camera described on `link`, given where the mount's link sits in `link` (`old_in_new`, e.g. from
    /// the fixed joints of the robot the calibration was made on): a gripper calibrated on one arm keeps its
    /// camera on another.
    pub fn moved_to(&self, link: &str, old_in_new: &Pose) -> Mount {
        Mount {
            link: link.to_string(),
            in_link: old_in_new.mul(&self.in_link),
            ..self.clone()
        }
    }

    /// The view of this mount when its link is at `link_pose` (base frame).
    pub fn view(&self, link_pose: &Pose, x_offset: usize) -> View {
        View {
            k: self.k,
            dist: self.dist,
            pose: link_pose.mul(&self.in_link),
            x_offset,
            width: self.width,
            height: self.height,
        }
    }
}

/// A view from the launcher's `get_camera_image(info=true)` / `get_camera_info` (K, distortion, pose_base,
/// x_offset, width, height): the launcher computes it from the same calibration file and the URDF.
pub fn view_from_launcher(v: &Value) -> Result<View, Error> {
    let bad = || Error::new("camera_info: a view is incomplete");
    let k = &v["K"];
    let num = |x: &Value| x.as_f64().ok_or_else(bad);
    let d = &v["distortion"];
    if d["model"]
        .as_str()
        .is_some_and(|m| !m.eq_ignore_ascii_case("pinhole"))
    {
        return Err(Error::new(
            "camera_info: only the pinhole lens model is supported",
        ));
    }
    let dist = |key: &str| d[key].as_f64().unwrap_or(0.0);
    let pose = &v["pose_base"];
    let pos: Vec<f64> = pose["pos"]
        .as_array()
        .ok_or_else(bad)?
        .iter()
        .filter_map(Value::as_f64)
        .collect();
    let quat: Vec<f64> = pose["quat_xyzw"]
        .as_array()
        .ok_or_else(bad)?
        .iter()
        .filter_map(Value::as_f64)
        .collect();
    let size = |key: &str| v[key].as_u64().map(|x| x as usize).ok_or_else(bad);
    Ok(View {
        k: [
            num(&k[0][0])?,
            num(&k[1][1])?,
            num(&k[0][2])?,
            num(&k[1][2])?,
        ],
        dist: ["k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"].map(dist),
        pose: Pose::from_xyzw(
            pos.try_into().map_err(|_| bad())?,
            quat.try_into().map_err(|_| bad())?,
        ),
        x_offset: size("x_offset")?,
        width: size("width")?,
        height: size("height")?,
    })
}

/// Standard base64 decoding (the launcher's image_base64).
pub fn base64_decode(s: &str) -> Result<Vec<u8>, Error> {
    let val = |c: u8| match c {
        b'A'..=b'Z' => Some(c - b'A'),
        b'a'..=b'z' => Some(c - b'a' + 26),
        b'0'..=b'9' => Some(c - b'0' + 52),
        b'+' => Some(62),
        b'/' => Some(63),
        _ => None,
    };
    let bytes: Vec<u8> = s
        .bytes()
        .filter(|c| !c.is_ascii_whitespace() && *c != b'=')
        .collect();
    let mut out = Vec::with_capacity(bytes.len() * 3 / 4);
    for chunk in bytes.chunks(4) {
        let mut n = 0u32;
        for (i, c) in chunk.iter().enumerate() {
            n |= (val(*c).ok_or_else(|| Error::new("base64: bad character"))? as u32)
                << (18 - 6 * i);
        }
        for i in 0..chunk.len().saturating_sub(1) {
            out.push((n >> (16 - 8 * i)) as u8);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < tol)
    }

    fn camera(p: Vec3, r: [[f64; 3]; 3]) -> View {
        View {
            k: [273.0, 273.0, 320.0, 240.0],
            dist: [-0.28, 0.08, 0.001, -0.0005, -0.01, 0.0, 0.0, 0.0],
            pose: Pose { p, r },
            x_offset: 0,
            width: 640,
            height: 480,
        }
    }

    // optical frame looking along base +x, image x along base -y, image y along base -z
    const FORWARD: [[f64; 3]; 3] = [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]];

    #[test]
    fn a_pixel_ray_goes_back_through_the_point_despite_distortion() {
        let v = camera([0.05, 0.03, 0.85], FORWARD);
        let p = [0.45, 0.18, 0.72];
        let (o, d) = v.ray(v.project(p));
        let along = dot(sub(p, o), d);
        let foot = [0, 1, 2].map(|i| o[i] + along * d[i]);
        assert!(close(foot, p, 1e-6), "{foot:?}");
    }

    #[test]
    fn two_views_triangulate_a_known_point() {
        let left = camera([0.05, 0.03, 0.85], FORWARD);
        let right = camera([0.05, -0.03, 0.85], FORWARD);
        let p = [0.43, 0.13, 0.706];
        let rays = [left.ray(left.project(p)), right.ray(right.project(p))];
        let (found, gap) = triangulate(&rays).unwrap();
        assert!(close(found, p, 1e-6), "{found:?}");
        assert!(gap < 1e-6);
        // a pixel off in one view: the rays no longer meet
        let [u, w] = right.project(p);
        let (_, gap) = triangulate(&[rays[0], right.ray([u, w + 3.0])]).unwrap();
        assert!(gap > 1e-3, "{gap}");
        assert!(triangulate(&[rays[0], rays[0]]).is_err());
    }

    #[test]
    fn triangulate_rejects_points_behind_cameras_and_non_finite_rays() {
        let left = camera([0.05, 0.03, 0.85], FORWARD);
        let right = camera([0.05, -0.03, 0.85], FORWARD);
        // Negative disparity: the two rays diverge in front and meet behind the cameras.
        let rays = [left.ray([310.0, 240.0]), right.ray([330.0, 240.0])];
        assert!(
            triangulate(&rays).is_err(),
            "rays meeting behind the cameras must be rejected: {:?}",
            triangulate(&rays)
        );
        let nan_ray = ([0.0, 0.0, 0.0], [f64::NAN, 0.0, 1.0]);
        assert!(
            triangulate(&[rays[0], nan_ray]).is_err(),
            "non-finite ray must be rejected"
        );
    }

    fn texture(width: usize, height: usize, shift: f64) -> Image {
        let f = |x: f64, y: f64| {
            128.0 + 60.0 * (x * 0.31).sin() * (y * 0.23).cos() + 40.0 * ((x + 2.0 * y) * 0.17).sin()
        };
        let px = (0..height)
            .flat_map(|y| (0..width).map(move |x| f(x as f64 + shift, y as f64) as u8))
            .collect();
        Image {
            width,
            height,
            channels: 1,
            px,
        }
    }

    #[test]
    fn ncc_finds_a_patch_shifted_by_a_fraction_of_a_pixel() {
        let left = texture(160, 80, 0.0);
        // right(x) = left(x + 12.4): the patch at x = 60 is at 47.6
        let right = texture(160, 80, 12.4);
        let ([x, y], score) = ncc_match(&left, &right, [60, 20, 30, 30], 40, 5, 4).unwrap();
        assert!((x - 47.6).abs() < 0.2, "{x}");
        assert!((y - 20.0).abs() < 0.2, "{y}");
        assert!(score > 0.95, "{score}");
        // a flat patch matches nothing
        let flat = Image {
            px: vec![90; 160 * 80],
            ..left.clone()
        };
        assert!(ncc_match(&flat, &right, [60, 20, 30, 30], 40, 5, 4).is_none());
    }

    fn calibration(rvec: Vec3, tvec: Vec3) -> String {
        let pinhole = json!({
            "camera_model": "pinhole",
            "resolution": {"width": 640, "height": 480},
            "intrinsic": {"fx": 273.0, "fy": 274.0, "cx": 320.0, "cy": 240.0,
                          "k1": -0.28, "k2": 0.08, "p1": 0.001, "p2": -0.0005, "k3": -0.01},
        });
        json!({
            "format": "uniclib_calibration",
            "intrinsics": {"head_left": pinhole, "head_right": pinhole},
            "extrinsics": {"head_stereo": {"cameras": [
                {"name": "head_left", "rvec": [0.0, 0.0, 0.0], "tvec": [0.0, 0.0, 0.0]},
                {"name": "head_right", "rvec": rvec, "tvec": tvec},
            ]}},
            "handeye": {"head": {"parent_link": "head_link", "T_link_cam": [
                [0.0, 0.0, 1.0, 0.08], [-1.0, 0.0, 0.0, 0.03], [0.0, -1.0, 0.0, 0.42], [0.0, 0.0, 0.0, 1.0],
            ]}},
        })
        .to_string()
    }

    #[test]
    fn the_head_pair_comes_from_the_calibration_file() {
        let c = Calibration::parse(&calibration([0.0, 0.0, 0.0], [60.1, 0.0, 0.0])).unwrap();
        let [l, r] = c.head().unwrap();
        assert_eq!(l.link, "head_link");
        assert_eq!(l.k, [273.0, 274.0, 320.0, 240.0]);
        assert_eq!((l.width, l.height), (640, 480));
        assert!(close(l.in_link.p, [0.08, 0.03, 0.42], 1e-12));
        // 60.1 mm along the left eye's x (image right) = base -y here
        assert!(
            close(r.in_link.p, [0.08, 0.03 - 0.0601, 0.42], 1e-9),
            "{:?}",
            r.in_link.p
        );
        assert_eq!(r.in_link.r, l.in_link.r);

        // a quarter turn about the optical axis: rodrigues
        let c = Calibration::parse(&calibration(
            [0.0, 0.0, std::f64::consts::FRAC_PI_2],
            [0.0; 3],
        ))
        .unwrap();
        let [l, r] = c.head().unwrap();
        let x_of_right = [0, 1, 2].map(|i| r.in_link.r[i][0]);
        let y_of_left = [0, 1, 2].map(|i| l.in_link.r[i][1]);
        assert!(close(x_of_right, y_of_left, 1e-12));

        assert!(Calibration::parse(r#"{"format": "something_else"}"#).is_err());
        let no_right = calibration([0.0; 3], [0.0; 3])
            .replace("\"name\":\"head_right\"", "\"name\":\"other\"");
        assert!(Calibration::parse(&no_right).unwrap().head().is_err());
    }

    #[test]
    fn a_rational_lens_round_trips() {
        // the simulator's wrist lens: OpenCV's rational model (k4 in the denominator)
        let mut v = camera([0.05, 0.03, 0.85], FORWARD);
        v.dist = [0.21, 0.0, 0.0033, -0.0007, 0.0, 0.61, 0.0, 0.0];
        let p = [0.45, 0.25, 0.70];
        let (o, d) = v.ray(v.project(p));
        let along = dot(sub(p, o), d);
        assert!(close([0, 1, 2].map(|i| o[i] + along * d[i]), p, 1e-6));
    }

    #[test]
    fn a_wrist_camera_moves_with_its_gripper() {
        let mut c: Value = serde_json::from_str(&calibration([0.0; 3], [60.0, 0.0, 0.0])).unwrap();
        c["intrinsics"]["left_wrist"] = c["intrinsics"]["head_left"].clone();
        c["intrinsics"]["left_wrist"]["intrinsic"]["k4"] = json!(0.6);
        c["handeye"]["left_arm"] = json!({"reference_link": "left_wrist_yaw_link", "T_wrist_cam": [
            [0.0, 0.0, 1.0, 0.12], [-1.0, 0.0, 0.0, -0.01], [0.0, -1.0, 0.0, 0.05], [0.0, 0.0, 0.0, 1.0],
        ]});
        let c = Calibration::parse(&c.to_string()).unwrap();
        let m = c.wrist("left").unwrap();
        assert_eq!(m.link, "left_wrist_yaw_link");
        assert_eq!(m.dist[5], 0.6);
        // the gripper base sits 0.05 m along the wrist link's x
        let wrist_in_gripper = Pose {
            p: [-0.05, 0.0, 0.0],
            ..Pose::IDENTITY
        };
        let g = m.moved_to("left_dex1_base_link", &wrist_in_gripper);
        assert_eq!(g.link, "left_dex1_base_link");
        assert!(close(g.in_link.p, [0.07, -0.01, 0.05], 1e-12));
        assert_eq!(g.in_link.r, m.in_link.r);
        assert!(c.wrist("right").is_err());
    }

    #[test]
    fn base64_round_trips() {
        assert_eq!(base64_decode("aGVsbG8=").unwrap(), b"hello");
        let data: Vec<u8> = (0..=255).collect();
        assert_eq!(base64_decode(&crate::session::base64(&data)).unwrap(), data);
        assert!(base64_decode("aGV*bG8=").is_err());
    }

    fn det(score: f64, b: [f64; 4]) -> Detection {
        Detection {
            label: String::new(),
            score,
            b,
        }
    }

    #[test]
    fn found_keeps_the_whole_object_and_drops_weak_boxes() {
        let example = Query::Example(Vec::new());
        let boxes = vec![
            det(0.97, [110.0, 110.0, 130.0, 130.0]), // a part of the object
            det(0.95, [100.0, 100.0, 150.0, 150.0]), // the object
            det(0.93, [300.0, 100.0, 340.0, 140.0]), // a look-alike
            det(0.6, [400.0, 100.0, 440.0, 140.0]),  // too weak for an example query
        ];
        let kept = found(boxes.clone(), &example);
        let b: Vec<_> = kept.iter().map(|d| d.b[0]).collect();
        assert_eq!(b, [100.0, 300.0]);
        // a name query accepts 0.6
        assert_eq!(found(boxes, &Query::Text("apple".into())).len(), 3);
    }

    /// A detector made of a shell script; `$(id)` is the id of the request just read into `$l`.
    async fn fake(script: &str, timeout_ms: u64) -> Result<ProcessDetector, Error> {
        let id = r#"id() { printf '%s\n' "$l" | sed 's/.*"id":\([0-9]*\).*/\1/'; }; "#;
        ProcessDetector::start(
            &format!("{id}{script}"),
            Duration::from_secs(5),
            Duration::from_millis(timeout_ms),
        )
        .await
    }

    fn pixel() -> Image {
        Image {
            width: 1,
            height: 1,
            channels: 3,
            px: vec![1, 2, 3],
        }
    }

    #[tokio::test]
    async fn the_detector_process_answers_with_boxes() {
        let d = fake(
            r#"echo '{"ready": true}'; while read l; do echo '{"id": '$(id)', "boxes": [{"label": "apple", "score": 0.8, "box": [1, 2, 3, 4]}]}'; done"#,
            2000,
        )
        .await
        .unwrap();
        let boxes = d
            .detect(&pixel(), &Query::Text("apple".into()))
            .await
            .unwrap();
        assert_eq!(
            boxes,
            [det(0.8, [1.0, 2.0, 3.0, 4.0])].map(|mut b| {
                b.label = "apple".into();
                b
            })
        );
    }

    #[tokio::test]
    async fn a_slow_detector_fails_and_is_not_asked_again() {
        // the first answer comes late; the second would come at once
        let d = fake(
            r#"echo '{"ready": true}'; read l; sleep 1; echo '{"id": '$(id)', "boxes": []}'; read l; echo '{"id": '$(id)', "boxes": []}'"#,
            200,
        )
        .await
        .unwrap();
        let q = Query::Text("apple".into());
        let e = d.detect(&pixel(), &q).await.unwrap_err();
        assert!(e.to_string().contains("no answer"), "{e}");
        let e = d.detect(&pixel(), &q).await.unwrap_err();
        assert!(e.to_string().contains("failed earlier"), "{e}");
    }

    #[tokio::test]
    async fn a_dead_or_complaining_detector_is_an_error() {
        let q = Query::Text("apple".into());
        let d = fake(r#"echo '{"ready": true}'; read l; exit 0"#, 2000)
            .await
            .unwrap();
        let e = d.detect(&pixel(), &q).await.unwrap_err();
        assert!(e.to_string().contains("ended"), "{e}");
        let d = fake(
            r#"echo '{"ready": true}'; read l; echo '{"id": '$(id)', "error": "out of memory"}'"#,
            2000,
        )
        .await
        .unwrap();
        let e = d.detect(&pixel(), &q).await.unwrap_err();
        assert!(e.to_string().contains("out of memory"), "{e}");
        assert!(fake("exit 1", 2000).await.is_err());
        assert!(fake("echo hello", 2000).await.is_err());
    }

    fn labels(boxes: &[Detection]) -> Vec<&str> {
        boxes.iter().map(|b| b.label.as_str()).collect()
    }

    #[tokio::test]
    async fn the_answer_to_a_dropped_request_is_never_taken_for_the_next() {
        // answer n is labelled n; the first comes late
        let d = fake(
            r#"echo '{"ready": true}'; n=0; while read l; do n=$((n+1)); [ $n = 1 ] && sleep 0.3; echo '{"id": '$(id)', "boxes": [{"label": "'$n'", "score": 0.9, "box": [0, 0, 1, 1]}]}'; done"#,
            2000,
        )
        .await
        .unwrap();
        let q = Query::Text("apple".into());
        let dropped = tokio::time::timeout(Duration::from_millis(50), d.detect(&pixel(), &q)).await;
        assert!(
            dropped.is_err(),
            "the first request should still be waiting"
        );
        assert_eq!(labels(&d.detect(&pixel(), &q).await.unwrap()), ["2"]);
        assert_eq!(labels(&d.detect(&pixel(), &q).await.unwrap()), ["3"]);
    }

    #[tokio::test]
    async fn a_request_dropped_half_written_does_not_spoil_the_next() {
        // the detector reads nothing for 0.3 s: a large request fills the pipe and is dropped mid-write; the
        // line it leaves (ended by the next request) is answered with an error without an id
        let d = fake(
            r#"echo '{"ready": true}'; sleep 0.3; while read l; do case "$l" in *'"height"'*'"height"'*) echo '{"id": null, "error": "not JSON"}';; *'"width"'*) echo '{"id": '$(id)', "boxes": [{"label": "whole", "score": 0.9, "box": [0, 0, 1, 1]}]}';; *) echo '{"id": null, "error": "not JSON"}';; esac; done"#,
            2000,
        )
        .await
        .unwrap();
        let q = Query::Text("apple".into());
        let big = Image {
            width: 400,
            height: 400,
            channels: 3,
            px: vec![7; 400 * 400 * 3],
        };
        let dropped = tokio::time::timeout(Duration::from_millis(50), d.detect(&big, &q)).await;
        assert!(
            dropped.is_err(),
            "the large request should still be being written"
        );
        assert_eq!(labels(&d.detect(&pixel(), &q).await.unwrap()), ["whole"]);
        assert_eq!(labels(&d.detect(&pixel(), &q).await.unwrap()), ["whole"]);
    }

    #[tokio::test]
    async fn an_answer_for_no_request_is_an_error() {
        let d = fake(
            r#"echo '{"ready": true}'; read l; echo '{"id": 99, "boxes": []}'"#,
            2000,
        )
        .await
        .unwrap();
        let q = Query::Text("apple".into());
        let e = d.detect(&pixel(), &q).await.unwrap_err();
        assert!(e.to_string().contains("another request"), "{e}");
        let e = d.detect(&pixel(), &q).await.unwrap_err();
        assert!(e.to_string().contains("failed earlier"), "{e}");
    }

    struct FixedDetector(Vec<Detection>);

    impl Detector for FixedDetector {
        async fn detect(&self, _image: &Image, _query: &Query) -> Result<Vec<Detection>, Error> {
            Ok(self.0.clone())
        }
    }

    fn sample_jpeg() -> Vec<u8> {
        let raw = include_bytes!("testdata/teleimager_right_wrist.zmtp");
        let start = raw.windows(2).position(|w| w == b"\xff\xd8").unwrap();
        raw[start..].to_vec()
    }

    #[tokio::test]
    async fn locate_head_skips_parallel_box_and_bounds_checks_crop_and_ncc() {
        // 1. ncc_match must return None (not underflow-panic) when right is smaller than the patch.
        let left = texture(160, 80, 0.0);
        let tiny_right = texture(10, 10, 0.0);
        assert!(ncc_match(&left, &tiny_right, [0, 0, 20, 20], 10, 5, 4).is_none());

        // 2. locate_head must skip a candidate whose stereo rays fail triangulation instead of
        //    aborting the whole frame with Err("the rays are parallel").
        let jpeg = sample_jpeg();
        let mut left_v = camera([0.05, 0.03, 0.85], FORWARD);
        left_v.width = 320;
        let mut right_v = camera([0.05, -0.03, 0.85], FORWARD);
        right_v.width = 320;
        let snap = Snapshot {
            jpeg: jpeg.clone(),
            views: vec![left_v.clone(), right_v],
        };
        let det = FixedDetector(vec![det(0.95, [80.0, 100.0, 200.0, 220.0])]);
        let found = locate_head(&det, &snap, &Query::Text("apple".into()))
            .await
            .expect("parallel rays on one candidate box must be skipped, not abort locate_head");
        assert!(found.is_empty(), "{found:?}");

        // 3. Out-of-bounds view crop must return Err rather than panicking.
        let mut bad_view = left_v;
        bad_view.x_offset = 600;
        bad_view.width = 640;
        let bad_snap = Snapshot {
            jpeg,
            views: vec![bad_view],
        };
        assert!(
            locate_views(
                &det,
                &[bad_snap.clone(), bad_snap],
                &Query::Text("apple".into())
            )
            .await
            .is_err()
        );
    }
}
