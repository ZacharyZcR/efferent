//! Two-view surface geometry from current, independently read Room Tidy calibrations.
use super::{Calibration, Intrinsics, Pos, camera_payload};
use crate::{driver::Driver, kin::norm, vision::triangulate};
use serde::Deserialize;
use serde_json::{Value, json};

// Geometric rejection limits, not bounds on position error under calibration bias.
const MIN_BASELINE_M: f64 = 0.02;
const MIN_ANGLE_DEG: f64 = 5.;
const MAX_RAY_GAP_M: f64 = 0.005;
const PIXEL_STEP: f64 = 0.25;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Feature {
    pub(crate) camera: String,
    pub(crate) pixel: [f64; 2],
}

impl Feature {
    async fn calibration<D: Driver>(&self, driver: &D) -> Result<Calibration, &'static str> {
        let data = camera_payload(driver, &self.camera)
            .await
            .map_err(|_| "camera_info unavailable; repeat both looks")?;
        if data["camera"] != self.camera {
            return Err("camera_info missing or mismatched camera");
        }
        serde_json::from_value(data).map_err(|_| "invalid camera_info")
    }
}

pub(crate) async fn read<D: Driver>(
    driver: &D,
    [a, b]: &[Feature; 2],
) -> Result<String, &'static str> {
    let first = a.calibration(driver).await?;
    let second = b.calibration(driver).await?;
    Ok(estimate([(&first, a.pixel), (&second, b.pixel)])?.to_string())
}

fn dot(a: Pos, b: Pos) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn difference(a: Pos, b: Pos) -> Pos {
    std::array::from_fn(|i| a[i] - b[i])
}

fn rotation([x, y, z]: [Pos; 3]) -> bool {
    const TOL: f64 = 1e-5;
    let cross = [
        x[1] * y[2] - x[2] * y[1],
        x[2] * y[0] - x[0] * y[2],
        x[0] * y[1] - x[1] * y[0],
    ];
    (norm(x) - 1.).abs() <= TOL
        && (norm(y) - 1.).abs() <= TOL
        && dot(x, y).abs() <= TOL
        && norm(difference(cross, z)) <= TOL
}

fn ray(info: &Calibration, pixel @ [u, v]: [f64; 2]) -> Result<(Pos, Pos), &'static str> {
    let (Some(w), Some(h)) = (info.width, info.height) else {
        return Err("missing camera_info dimensions");
    };
    let Intrinsics { fx, fy, cx, cy } = info.intrinsics;
    let origin = info.extrinsics.pos;
    if ![fx, fy, cx, cy].into_iter().all(f64::is_finite)
        || fx <= 0.
        || fy <= 0.
        || !(0.0..f64::from(w)).contains(&cx)
        || !(0.0..f64::from(h)).contains(&cy)
        || !origin.into_iter().all(f64::is_finite)
        || !rotation(info.extrinsics.rot_world_from_cam)
    {
        return Err("invalid camera_info calibration");
    }
    if !(0.0..f64::from(w)).contains(&u) || !(0.0..f64::from(h)).contains(&v) {
        return Err("pixel outside camera image");
    }
    Ok((origin, direction(info, pixel)?))
}

fn direction(info: &Calibration, [u, v]: [f64; 2]) -> Result<Pos, &'static str> {
    let Intrinsics { fx, fy, cx, cy } = info.intrinsics;
    let local = [(u - cx) / fx, (cy - v) / fy, -1.];
    let direction = info
        .extrinsics
        .rot_world_from_cam
        .map(|row| dot(row, local));
    let length = norm(direction);
    if !length.is_finite() || length == 0. {
        return Err("invalid camera ray");
    }
    Ok(direction.map(|x| x / length))
}

fn pixel_sensitivity(
    views: [(&Calibration, [f64; 2]); 2],
    rays: [(Pos, Pos); 2],
) -> Result<f64, &'static str> {
    let mut max_gain: f64 = 0.;
    for (i, (info, pixel)) in views.into_iter().enumerate() {
        for axis in 0..2 {
            // Extend the pinhole model beyond the image for derivatives; never clamp edge pixels.
            let [minus, plus] = [-PIXEL_STEP, PIXEL_STEP].map(|step| {
                let mut shifted = pixel;
                shifted[axis] += step;
                let mut rays = rays;
                rays[i].1 = direction(info, shifted)?;
                triangulate(&rays)
                    .map(|(pos, _)| pos)
                    .map_err(|_| "perturbed rays do not give a forward intersection")
            });
            let gain = norm(difference(plus?, minus?)) / (2. * PIXEL_STEP);
            if !gain.is_finite() {
                return Err("non-finite pixel sensitivity");
            }
            max_gain = max_gain.max(gain);
        }
    }
    Ok(max_gain)
}

fn estimate(views: [(&Calibration, [f64; 2]); 2]) -> Result<Value, &'static str> {
    let [a, b] = views.map(|(info, pixel)| ray(info, pixel));
    let (a, b) = (a?, b?);
    let baseline = norm(difference(a.0, b.0));
    if !baseline.is_finite() || baseline < MIN_BASELINE_M {
        return Err("insufficient camera baseline");
    }
    let angle = dot(a.1, b.1).clamp(-1., 1.).acos().to_degrees();
    if !(MIN_ANGLE_DEG..=180. - MIN_ANGLE_DEG).contains(&angle) {
        return Err("insufficient parallax; choose another viewpoint and repeat both looks");
    }
    let (pos, gap) =
        triangulate(&[a, b]).map_err(|_| "rays do not meet in front of both cameras")?;
    for (info, _) in views {
        let forward = info.extrinsics.rot_world_from_cam.map(|row| -row[2]);
        let depth = dot(difference(pos, info.extrinsics.pos), forward);
        if !depth.is_finite() || depth <= 0. {
            return Err("feature is not in front of both cameras");
        }
    }
    if !gap.is_finite() || gap > MAX_RAY_GAP_M {
        return Err("rays disagree; repeat both looks and match the same static feature");
    }
    let sensitivity = match pixel_sensitivity(views, [a, b]) {
        Ok(gain) => json!({"step_px":PIXEL_STEP,"max_axis_gain_m_per_px":gain}),
        // A neighbouring ray can fail even when the original point passed all geometry checks.
        Err(reason) => json!({"step_px":PIXEL_STEP,"max_axis_gain_m_per_px":null,"reason":reason}),
    };
    Ok(json!({"status":"ok", "kind":"surface_feature", "pos":pos,
              "ray_gap_m":gap, "angle_deg":angle, "baseline_m":baseline,
              "pixel_sensitivity":sensitivity}))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pack::universal::vision::Extrinsics;

    fn camera(x: f64) -> Calibration {
        Calibration {
            width: Some(640),
            height: Some(480),
            intrinsics: Intrinsics {
                fx: 500.,
                fy: 500.,
                cx: 320.,
                cy: 240.,
            },
            extrinsics: Extrinsics {
                pos: [x, 0., 1.],
                rot_world_from_cam: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            },
        }
    }

    #[test]
    fn rejects_invalid_pinhole_and_non_rigid_camera_frames() {
        let mut c = camera(0.);
        assert!(ray(&c, [639., 479.]).is_ok());
        c.intrinsics.fx = f64::INFINITY;
        assert!(ray(&c, [320., 240.]).is_err());
        c.intrinsics.fx = 0.;
        assert!(ray(&c, [320., 240.]).is_err());
        c = camera(0.);
        c.extrinsics.pos[1] = f64::NAN;
        assert!(ray(&c, [320., 240.]).is_err());
        for row in [
            [0., 0., -1.],
            [0., 0., 2.],
            [1., 0., 0.],
            [0., 0., f64::NAN],
        ] {
            let mut c = camera(0.);
            c.extrinsics.rot_world_from_cam[2] = row;
            assert!(ray(&c, [320., 240.]).is_err());
        }
    }

    #[test]
    fn rejects_weak_geometry_diverging_rays_and_inconsistent_matches() {
        let first = camera(0.);
        let measure = |x, pixel| estimate([(&first, [320., 240.]), (&camera(x), pixel)]);
        assert!(measure(0.001, [220., 240.]).is_err());
        assert!(measure(0.2, [319., 240.]).is_err());
        assert!(measure(0.2, [420., 240.]).is_err());
        assert!(measure(0.2, [220., 250.]).is_err());
        let point = measure(0.2, [220., 241.]).unwrap();
        let gap = point["ray_gap_m"].as_f64().unwrap();
        assert!((0.0019..0.0021).contains(&gap));
    }

    fn features(pixels: [[f64; 2]; 2]) -> [Feature; 2] {
        pixels.map(|pixel| serde_json::from_value(json!({"camera":"head","pixel":pixel})).unwrap())
    }

    #[test]
    fn subpixel_round_trip_removes_integer_quantization_error() {
        let first = camera(0.);
        let second = camera(0.2);
        let target = [0.07325, -0.04175, 0.37];
        let depth = 1. - target[2];
        let pixels = [
            [
                320. + 500. * target[0] / depth,
                240. - 500. * target[1] / depth,
            ],
            [
                320. + 500. * (target[0] - 0.2) / depth,
                240. - 500. * target[1] / depth,
            ],
        ];
        let [a, b] = features(pixels);
        let exact = estimate([(&first, a.pixel), (&second, b.pixel)]).unwrap();
        assert!(
            norm(difference(
                serde_json::from_value(exact["pos"].clone()).unwrap(),
                target
            )) < 1e-9
        );
        let [a, b]: [Feature; 2] = pixels.map(|pixel| {
            serde_json::from_value(json!({"camera":"head","pixel":pixel.map(|x|x.round() as u32)}))
                .unwrap()
        });
        let rounded = estimate([(&first, a.pixel), (&second, b.pixel)]).unwrap();
        assert!(
            norm(difference(
                serde_json::from_value(rounded["pos"].clone()).unwrap(),
                target
            )) > 0.0001
        );
    }

    #[test]
    fn integer_pixels_have_analytic_local_sensitivity_that_grows_with_range() {
        let first = camera(0.);
        let second = camera(0.2);
        let [a, b]: [Feature; 2] = [json!([420, 240]), json!([220, 240])]
            .map(|pixel| serde_json::from_value(json!({"camera":"head","pixel":pixel})).unwrap());
        let point = estimate([(&first, a.pixel), (&second, b.pixel)]).unwrap();
        let gain = point["pixel_sensitivity"]["max_axis_gain_m_per_px"]
            .as_f64()
            .unwrap();
        // Rectified pair: dX/du = 0.0005 m/px and |dZ/du| = 0.0025 m/px.
        assert!((gain - 0.0005_f64.hypot(0.0025)).abs() < 1e-8, "{gain}");
        let [a, b] = features([[370., 240.], [270., 240.]]);
        let far = estimate([(&first, a.pixel), (&second, b.pixel)]).unwrap();
        assert!(
            far["pixel_sensitivity"]["max_axis_gain_m_per_px"]
                .as_f64()
                .unwrap()
                > 3.5 * gain
        );
    }

    #[test]
    fn edge_pixels_keep_unclamped_mathematical_sensitivity() {
        let first = camera(0.);
        for (x, pixels) in [
            (-0.2, [[0., 0.], [200., 0.]]),
            (0.2, [[639.875, 479.875], [439.875, 479.875]]),
        ] {
            let second = camera(x);
            let [a, b] = features(pixels);
            let point = estimate([(&first, a.pixel), (&second, b.pixel)]).unwrap();
            let measured = point["pixel_sensitivity"]["max_axis_gain_m_per_px"]
                .as_f64()
                .unwrap();
            let center: Pos = serde_json::from_value(point["pos"].clone()).unwrap();
            let mut forward_gain: f64 = 0.;
            for view in 0..2 {
                for axis in 0..2 {
                    let mut shifted = pixels;
                    shifted[view][axis] += 0.001;
                    let [a, b] = features(shifted);
                    let shifted = estimate([(&first, a.pixel), (&second, b.pixel)]).unwrap();
                    let position: Pos = serde_json::from_value(shifted["pos"].clone()).unwrap();
                    forward_gain = forward_gain.max(norm(difference(position, center)) / 0.001);
                }
            }
            assert!(
                (measured / forward_gain - 1.).abs() < 0.001,
                "{measured} vs {forward_gain}"
            );
        }
    }

    #[test]
    fn nonfinite_negative_and_outside_pixels_are_rejected() {
        let c = camera(0.);
        for pixel in [
            [f64::NAN, 240.],
            [320., f64::INFINITY],
            [f64::NEG_INFINITY, 0.],
            [-0.001, 240.],
            [320., -0.001],
            [640., 240.],
            [320., 480.],
        ] {
            assert!(ray(&c, pixel).is_err(), "{pixel:?}");
        }
    }

    #[test]
    fn unavailable_sensitivity_never_rejects_valid_geometry_or_fabricates_zero_gain() {
        let mut first = camera(0.);
        let mut second = camera(0.2);
        first.intrinsics.fx = 0.5;
        second.intrinsics.fx = 0.5;
        let point = estimate([(&first, [320.05, 240.]), (&second, [319.95, 240.])]).unwrap();
        assert_eq!(point["status"], "ok");
        assert!(point["pixel_sensitivity"]["max_axis_gain_m_per_px"].is_null());
        assert!(
            point["pixel_sensitivity"]["reason"]
                .as_str()
                .unwrap()
                .contains("perturbed")
        );
    }
}
