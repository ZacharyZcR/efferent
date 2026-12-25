use super::*;

fn match_pixels() -> Value {
    json!({"views":[
        {"camera":"head", "pixel":[420,190]},
        {"camera":"right_wrist", "pixel":[370,140]}
    ]})
}

#[test]
fn triangulate_requires_two_distinct_onboard_views_in_vision_only() {
    let mut h = hello();
    h.capabilities.base.observations.retain(|o| o != "depth");
    for control in [Control::Skill, Control::Raw] {
        let oracle = RoomTidy::with_control(&h, Perception::Oracle, control).unwrap();
        assert!(oracle.parse_call("triangulate", match_pixels()).is_err());
        let pack = RoomTidy::with_control(&h, Perception::Vision, control).unwrap();
        let tools = pack.tools();
        let tool = tools
            .as_array()
            .unwrap()
            .iter()
            .find(|t| t["function"]["name"] == "triangulate")
            .expect("triangulate should be available even without depth");
        let views = &tool["function"]["parameters"]["properties"]["views"];
        assert_eq!(views["minItems"], 2);
        assert_eq!(views["maxItems"], 2);
        assert!(matches!(
            pack.parse_call("triangulate", match_pixels()),
            Ok(ToolCall::Read(_))
        ));
        let pair = match_pixels()["views"].clone();
        for args in [
            json!({"views":[pair[0]]}),
            json!({"views":[pair[0],pair[1],pair[0]]}),
            json!({"views":[pair[0],{"camera":"head","pixel":[0,0]}]}),
            json!({"views":[pair[0],{"camera":"desk","pixel":[0,0]}]}),
            json!({"views":[pair[0],{"camera":"left_wrist","pixel":[-1,0]}]}),
            json!({"views":[pair[0],{"camera":"left_wrist","pixel":[null,0]}]}),
            json!({"views":[pair[0],{"camera":"left_wrist","pixel":[0,0],"pos":[0,0,0]}]}),
            json!({"views":pair,"object_id":"keys"}),
        ] {
            assert!(
                pack.parse_call("triangulate", args.clone()).is_err(),
                "{args}"
            );
        }
    }
}

fn cameras() -> Value {
    let mut info = json!({
        "camera":"head", "width":640, "height":480,
        "intrinsics":{"fx":500,"fy":500,"cx":320,"cy":240},
        "extrinsics":{"pos":[0,0,1],"rot_world_from_cam":[[1,0,0],[0,1,0],[0,0,1]]},
        "objects":[{"id":"hidden","pos":[2,3,4]}], "diagnostic":"private"
    });
    let head = info.clone();
    info["camera"] = json!("right_wrist");
    info["extrinsics"] = json!({"pos":[0.2,0,1],"rot_world_from_cam":[[0,-1,0],[1,0,0],[0,0,1]]});
    json!({"head":head, "right_wrist":info})
}

async fn measure(pack: &RoomTidy, robot: &Fake, args: Value) -> String {
    let ToolCall::Read(call) = pack.parse_call("triangulate", args).unwrap() else {
        panic!("triangulation must be read-only");
    };
    let mut images = Vec::new();
    let reply = pack.read(robot, call, &mut images).await;
    assert!(images.is_empty());
    assert!(!reply.contains("hidden") && !reply.contains("private"));
    reply
}

#[tokio::test]
async fn triangulate_reads_only_current_calibrations_and_never_reuses_a_failed_view() {
    let mut robot = Fake::new(R4);
    let pack = RoomTidy::with_control(&robot.hello, Perception::Vision, Control::Raw).unwrap();
    for z in [1., 1.25] {
        let mut info = cameras();
        for camera in ["head", "right_wrist"] {
            info[camera]["extrinsics"]["pos"][2] = json!(z);
        }
        robot.calibrations = Some(info);
        let reply = measure(&pack, &robot, match_pixels()).await;
        let point: Value = serde_json::from_str(&reply).unwrap_or_else(|_| panic!("{reply}"));
        assert_eq!(point["status"], "ok");
        assert_eq!(point["kind"], "surface_feature");
        assert!(distance(pos(&point["pos"]).unwrap(), [0.1, 0.05, z - 0.5]) < 1e-9);
        assert!(point["ray_gap_m"].as_f64().unwrap() < 1e-7);
        assert!((point["angle_deg"].as_f64().unwrap() - 22.51).abs() < 0.02);
        assert!((point["baseline_m"].as_f64().unwrap() - 0.2).abs() < 1e-9);
    }
    let mut info = cameras();
    info.as_object_mut().unwrap().remove("right_wrist");
    robot.calibrations = Some(info);
    let error = measure(&pack, &robot, match_pixels()).await;
    assert!(
        error.contains("camera_info") && !error.contains("\"pos\""),
        "{error}"
    );
}

#[tokio::test]
async fn triangulate_rejects_mislabeled_calibration_and_out_of_bounds_pixels() {
    let mut robot = Fake::new(R4);
    let pack = RoomTidy::new(&robot.hello, Perception::Vision).unwrap();
    for (field, bad) in [
        ("camera", json!("head")),
        ("width", json!(370)),
        ("height", json!(140)),
        ("width", Value::Null),
    ] {
        let mut info = cameras();
        info["right_wrist"][field] = bad;
        robot.calibrations = Some(info);
        let error = measure(&pack, &robot, match_pixels()).await;
        assert!(!error.contains("\"pos\""), "{error}");
    }
}

#[tokio::test]
async fn subpixel_input_preserves_integer_calls_and_reports_local_pixel_sensitivity() {
    let mut robot = Fake::new(R4);
    robot.calibrations = Some(cameras());
    let pack = RoomTidy::with_control(&robot.hello, Perception::Vision, Control::Raw).unwrap();
    let integer: Value =
        serde_json::from_str(&measure(&pack, &robot, match_pixels()).await).unwrap();
    let args = json!({"views":[
        {"camera":"head","pixel":[420.25,189.75]},
        {"camera":"right_wrist","pixel":[370.25,140.25]}
    ]});
    let fractional: Value = serde_json::from_str(&measure(&pack, &robot, args).await).unwrap();
    // Two rotated views of [0.10025, 0.05025, 0.5], not rounded pixels or shifted centres.
    assert!(distance(pos(&fractional["pos"]).unwrap(), [0.10025, 0.05025, 0.5]) < 1e-9);
    assert!(distance(pos(&integer["pos"]).unwrap(), [0.1, 0.05, 0.5]) < 1e-9);
    for reply in [integer, fractional] {
        assert_eq!(reply["pixel_sensitivity"]["step_px"], 0.25);
        let gain = reply["pixel_sensitivity"]["max_axis_gain_m_per_px"]
            .as_f64()
            .unwrap();
        assert!(gain.is_finite() && gain > 0.);
    }
}

#[test]
fn subpixel_schema_is_separate_from_integer_depth_pixels_and_rejects_invalid_input() {
    let pack = RoomTidy::new(&hello(), Perception::Vision).unwrap();
    let tools = pack.tools();
    let properties = |name: &str| {
        tools
            .as_array()
            .unwrap()
            .iter()
            .find(|t| t["function"]["name"] == name)
            .unwrap()["function"]["parameters"]["properties"]
            .clone()
    };
    assert_eq!(
        properties("probe_depth")["pixels"]["items"]["items"]["type"],
        "integer"
    );
    assert_eq!(
        properties("triangulate")["views"]["items"]["properties"]["pixel"]["items"]["type"],
        "number"
    );
    assert!(
        pack.parse_call("probe_depth", json!({"camera":"head","pixels":[[1.25,2]]}))
            .is_err()
    );
    let mut args = match_pixels();
    for bad in [
        json!([-0.01, 0]),
        json!([0, -0.01]),
        json!([null, 0]),
        json!(["NaN", 0]),
        json!([true, 0]),
        json!([0]),
        json!([0, 1, 2]),
    ] {
        args["views"][0]["pixel"] = bad;
        assert!(
            pack.parse_call("triangulate", args.clone()).is_err(),
            "{args}"
        );
    }
}

#[tokio::test]
async fn subpixel_bounds_use_actual_floating_coordinates() {
    let mut robot = Fake::new(R4);
    robot.calibrations = Some(cameras());
    let pack = RoomTidy::new(&robot.hello, Perception::Vision).unwrap();
    for pixel in [
        [640., 190.],
        [420., 480.],
        [640.001, 190.],
        [420., 480.001],
        [1e308, 190.],
    ] {
        let mut args = match_pixels();
        args["views"][0]["pixel"] = json!(pixel);
        let reply = measure(&pack, &robot, args).await;
        assert!(
            reply.contains("pixel outside camera image") && !reply.contains("\"pos\""),
            "{reply}"
        );
    }
}
