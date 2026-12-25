//! Public observations for simulated drivers only. Untested on hardware.
use super::{Pos, Workspace};
use crate::{driver::Driver, session::base64};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

pub(crate) mod triangulation;

// Keep diagnostics intact. Only TCP and calibration carry public positions.
pub(crate) fn redact(payload: &mut Value) {
    fn visit(v: &mut Value, public_pose: bool) {
        match v {
            Value::Array(items) => items.iter_mut().for_each(|item| visit(item, false)),
            Value::Object(fields) => fields.retain(|key, value| {
                match key.as_str() {
                    "holding_id" | "object" | "objects" | "object_id" | "object_pose"
                    | "object_pos" | "held_object" | "size_m" | "fragile" | "color"
                    | "deform_strain" | "shattered" => {
                        return false;
                    }
                    "pose" | "pos" | "quat_xyzw" if !public_pose => return false,
                    _ => {}
                }
                visit(
                    value,
                    matches!(key.as_str(), "tcp" | "extrinsics" | "pose_base"),
                );
                true
            }),
            _ => {}
        }
    }
    visit(payload, false);
}

fn numbers(v: &Value) -> bool {
    v.as_array()
        .is_some_and(|xs| xs.iter().all(Value::is_number))
}

// Rebuild every nested record. A driver may add private fields anywhere.
fn fields(v: &Value, keys: &[&str]) -> Value {
    let mut out = json!({});
    for &key in keys {
        let x = &v[key];
        let valid = match key {
            "id" | "kind" => x.is_string(),
            "axis" => x.is_string() || numbers(x),
            "open" | "holding" => x.is_boolean(),
            "normal_n" | "q" => numbers(x) || x.is_number(),
            "qd" | "quat_xyzw" | "pos" | "lo" | "hi" => numbers(x),
            _ => x.is_number(),
        };
        if valid {
            out[key] = x.clone();
        }
    }
    out
}

fn arm(s: &Value) -> Value {
    let mut out = fields(s, &["q", "qd"]);
    out["tcp"] = fields(&s["tcp"], &["pos", "quat_xyzw"]);
    out["gripper"] = fields(&s["gripper"], &["open", "holding", "width_m", "normal_n"]);
    out["gripper"]["holding_id"] = Value::Null;
    out
}

pub(crate) fn scene(s: &Value, workspace: Workspace) -> Value {
    let mut out = if workspace.arms == 2 {
        let mut both = fields(s, &["q", "qd"]);
        for side in ["left", "right"] {
            both[side] = arm(&s[side]);
        }
        both
    } else {
        arm(s)
    };
    if s["time_s"].is_number() {
        out["time_s"] = s["time_s"].clone();
    }
    if s["keepout_violated"].is_boolean() {
        out["keepout_violated"] = s["keepout_violated"].clone();
    }
    for (name, keys) in [
        ("zones", &["id", "kind", "lo", "hi"][..]),
        ("fixtures", &["id", "kind", "axis", "q", "speed_mps"][..]),
    ] {
        out[name] = Value::Array(
            s[name]
                .as_array()
                .into_iter()
                .flatten()
                .map(|v| fields(v, keys))
                .collect(),
        );
    }
    out
}

#[derive(Deserialize, Serialize)]
struct Calibration {
    width: Option<u32>,
    height: Option<u32>,
    intrinsics: Intrinsics,
    extrinsics: Extrinsics,
}

#[derive(Deserialize, Serialize)]
struct Intrinsics {
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
}

#[derive(Deserialize, Serialize)]
struct Extrinsics {
    pos: Pos,
    rot_world_from_cam: [Pos; 3],
}

fn calibration(v: Value) -> Option<Calibration> {
    if v.get("intrinsics").is_some() {
        return serde_json::from_value(v).ok();
    }
    // Launcher-style pinhole poses use +Y down, +Z forward.
    let view = crate::vision::view_from_launcher(&v).ok()?;
    if view.dist != [0.; 8] || view.x_offset != 0 {
        return None;
    }
    let [fx, fy, cx, cy] = view.k;
    Some(Calibration {
        width: Some(view.width.try_into().ok()?),
        height: Some(view.height.try_into().ok()?),
        intrinsics: Intrinsics { fx, fy, cx, cy },
        extrinsics: Extrinsics {
            pos: view.pose.p,
            rot_world_from_cam: view.pose.r.map(|[x, y, z]| [x, -y, -z]),
        },
    })
}

pub(crate) async fn look<D: Driver>(driver: &D, camera: &str, images: &mut Vec<Value>) -> String {
    let jpeg = match driver
        .observe("image", json!({"camera":camera}))
        .await
        .and_then(|o| o.into_bytes())
    {
        Ok(jpeg) => jpeg,
        Err(e) => return e.to_string(),
    };
    if !jpeg.starts_with(&[0xff, 0xd8]) || !jpeg.ends_with(&[0xff, 0xd9]) {
        return "invalid JPEG".into();
    }
    let url = format!("data:image/jpeg;base64,{}", base64(&jpeg));
    images.push(json!({"type":"image_url","image_url":{"url":url}}));
    let info = match camera_info(driver, camera).await {
        Ok(info) => info,
        Err(e) => return format!("{camera}: camera_info unavailable: {e}"),
    };
    let mut result = json!(info);
    result["camera"] = json!(camera);
    result.to_string()
}

async fn camera_payload<D: Driver>(driver: &D, camera: &str) -> Result<Value, crate::Error> {
    let mut data = driver
        .observe("camera_info", json!({"camera":camera}))
        .await?
        .into_json()?;
    redact(&mut data);
    Ok(data)
}

async fn camera_info<D: Driver>(driver: &D, camera: &str) -> Result<Calibration, crate::Error> {
    Some(camera_payload(driver, camera).await?)
        .filter(|v| v.get("camera").is_none_or(|c| c == camera))
        .and_then(calibration)
        .filter(|c| c.intrinsics.fx > 0. && c.intrinsics.fy > 0.)
        .ok_or_else(|| crate::Error::new("image has no calibration"))
}

pub(crate) const MAX_PIXELS: usize = 32;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Probe {
    pub camera: String,
    pub pixels: Vec<[u32; 2]>,
}

#[derive(Deserialize)]
struct Depth {
    camera: String,
    width: u32,
    height: u32,
    encoding: String,
    scale_m: f64,
    depth_png_base64: String,
}

impl Depth {
    fn decode(&self) -> Option<Vec<u8>> {
        let bytes = crate::vision::base64_decode(&self.depth_png_base64).ok()?;
        let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
            .read_info()
            .ok()?;
        let info = reader.info();
        if info.size() != (self.width, self.height)
            || info.color_type != png::ColorType::Grayscale
            || info.bit_depth != png::BitDepth::Sixteen
            || info.animation_control.is_some()
        {
            return None;
        }
        let size = reader
            .output_buffer_size()
            .filter(|&n| n <= 64 * 1024 * 1024)?;
        let mut data = vec![0; size];
        reader.next_frame(&mut data).ok()?;
        reader.finish().ok()?;
        Some(data)
    }
}

impl Calibration {
    fn unproject(&self, [u, v]: [u32; 2], z: f64) -> Pos {
        let Intrinsics { fx, fy, cx, cy } = self.intrinsics;
        let x = (f64::from(u) - cx) * z / fx;
        let y = (cy - f64::from(v)) * z / fy;
        std::array::from_fn(|i| {
            let [a, b, c] = self.extrinsics.rot_world_from_cam[i];
            self.extrinsics.pos[i] + a * x + b * y - c * z
        })
    }
}

impl Probe {
    pub(crate) async fn read<D: Driver>(&self, driver: &D) -> Result<String, &'static str> {
        let mut data = driver
            .observe("depth", json!({"camera":self.camera}))
            .await
            .and_then(|o| o.into_json())
            .map_err(|_| "depth unavailable")?;
        // Redact driver payloads only. Every public position below is computed from a pixel.
        redact(&mut data);
        let depth: Depth = serde_json::from_value(data).map_err(|_| "invalid depth data")?;
        let info = camera_info(driver, &self.camera)
            .await
            .map_err(|_| "camera_info unavailable")?;
        if depth.camera != self.camera
            || depth.encoding != "png16"
            || depth.scale_m <= 0.
            || info.width.is_some_and(|w| w != depth.width)
            || info.height.is_some_and(|h| h != depth.height)
        {
            return Err("invalid depth metadata or calibration");
        }
        if self
            .pixels
            .iter()
            .any(|&[u, v]| u >= depth.width || v >= depth.height)
        {
            return Err("pixel outside depth image");
        }
        let samples = depth.decode().ok_or("invalid png16 depth image")?;
        let mut points = Vec::with_capacity(self.pixels.len());
        for &pixel @ [u, v] in &self.pixels {
            let i = 2 * (v as usize * depth.width as usize + u as usize);
            let value = u16::from_be_bytes([samples[i], samples[i + 1]]);
            if value == 0 {
                points.push(json!({"pixel":pixel,"depth_m":null,"pos":null,"status":"depth_hole"}));
                continue;
            }
            let z = f64::from(value) * depth.scale_m;
            let pos = info.unproject(pixel, z);
            if !z.is_finite() || !pos.into_iter().all(f64::is_finite) {
                return Err("invalid depth projection");
            }
            points.push(json!({"pixel":pixel,"depth_m":z,"pos":pos,"status":"ok"}));
        }
        Ok(Value::Array(points).to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn optical_pinhole_is_converted_to_world_rays() {
        let info = calibration(json!({
            "width":640, "height":480, "x_offset":0,
            "K":[[560,0,320],[0,560,240],[0,0,1]], "distortion":{"model":"pinhole"},
            "pose_base":{"pos":[0.4,0,1.18],"quat_xyzw":[1,0,0,0]}
        }))
        .unwrap();
        assert_eq!(info.intrinsics.fx, 560.);
        assert_eq!(info.extrinsics.pos, [0.4, 0., 1.18]);
        assert_eq!(
            info.extrinsics.rot_world_from_cam,
            [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
        );
    }
}
