use super::*;
use crate::{
    eval::ScriptedModel,
    kin::Pose,
    model::Model,
    vision::{Image, View, base64_decode, triangulate},
};

const SECRET: &str = "private_id_7359";
const XYZ: [f64; 3] = [1.410157, -0.210213, 0.030113];

fn clean(text: &str) {
    for forbidden in [
        SECRET, "1.410157", "0.210213", "0.030113", "objects", "size_m", "fragile",
    ] {
        assert!(!text.contains(forbidden), "leaked {forbidden}");
    }
}

fn fake(id: &str) -> Fake {
    let mut fake = Fake::new(id);
    let caps = &mut fake.hello.capabilities.base;
    caps.observations.push("image".into());
    caps.commands[1].result_key = Some("gripper".into());
    {
        let mut w = fake.world.lock().unwrap();
        w.state["objects"][0]["pos"] = json!(XYZ);
        w.state["tcp"]["debug"] = json!(SECRET);
        w.state["zones"][0]["object"] = json!(SECRET);
        w.state["gripper"]["debug"] = json!(SECRET);
        w.frames.clear();
        w.sample(json!([]));
    }
    fake
}

// Baseline grayscale JPEG. One bright 8x8 block at the projected pixel.
// Only DC changes (0 or +/-96) and end-of-block codes are needed.
fn jpeg(u: f64, v: f64) -> Vec<u8> {
    let target = (v as usize / 8) * 32 + u as usize / 8;
    let mut out = vec![0xff, 0xd8, 0xff, 0xdb, 0, 67, 0];
    out.extend([8; 64]);
    out.extend([0xff, 0xc0, 0, 11, 8, 1, 0, 1, 0, 1, 1, 0x11, 0]);
    out.extend([0xff, 0xc4, 0, 39, 0, 1, 1]);
    out.extend([0; 14]);
    out.extend([0, 7, 0x10, 1]);
    out.extend([0; 15]);
    out.extend([0, 0xff, 0xda, 0, 8, 1, 1, 0, 0, 63, 0]);
    let mut bits = String::new();
    for i in 0..1024 {
        bits.push_str(if i == target {
            "1011000000"
        } else if i == target + 1 {
            "1000111110"
        } else {
            "00"
        });
    }
    for chunk in bits.as_bytes().as_chunks::<8>().0 {
        let b = chunk.iter().fold(0u8, |b, x| b * 2 + (x - b'0'));
        out.push(b);
        if b == 255 {
            out.push(0);
        }
    }
    out.extend([0xff, 0xd9]);
    out
}

// Only the simulated camera reads the private object pose.
pub(super) fn camera(s: &Value, what: &str, args: &Value) -> Result<Observation, Error> {
    let name = args["camera"].as_str().unwrap();
    let x = match name {
        "desk" | "studio" => 1.35,
        "overhead" => 1.51,
        _ => panic!(),
    };
    let info = json!({
        "camera":name,"width":256,"height":256,
        "intrinsics":{"fx":800.,"fy":800.,"cx":124.,"cy":124.,"debug":SECRET},
        "extrinsics":{"pos":[x,-0.15,1.03],"rot_world_from_cam":[[1,0,0],[0,1,0],[0,0,1]],"objects":s["objects"]},
        "debug":SECRET
    });
    match what {
        "camera_info" if name == "studio" => Err(Error::new(format!("{SECRET}: {XYZ:?}"))),
        "camera_info" => Ok(Observation::Json(info)),
        "image" => {
            let [u, v] = view(&info).project(pos(&s["objects"][0]["pos"]).unwrap());
            Ok(Observation::Bytes(jpeg(u, v)))
        }
        _ => panic!(),
    }
}

fn view(info: &Value) -> View {
    let k = &info["intrinsics"];
    let e = &info["extrinsics"];
    let r: [[f64; 3]; 3] = serde_json::from_value(e["rot_world_from_cam"].clone()).unwrap();
    View {
        k: ["fx", "fy", "cx", "cy"].map(|key| k[key].as_f64().unwrap()),
        dist: [0.; 8],
        pose: Pose {
            p: pos(&e["pos"]).unwrap(),
            r: r.map(|[x, y, z]| [x, -y, -z]),
        },
        x_offset: 0,
        width: info["width"].as_u64().unwrap() as usize,
        height: info["height"].as_u64().unwrap() as usize,
    }
}

fn locate(messages: &[Value]) -> [f64; 3] {
    let mut rays = vec![];
    for pair in messages.windows(2) {
        let Some(url) = pair[1]["content"][0]["image_url"]["url"].as_str() else {
            continue;
        };
        let info: Value = serde_json::from_str(pair[0]["content"].as_str().unwrap()).unwrap();
        let data = base64_decode(url.strip_prefix("data:image/jpeg;base64,").unwrap()).unwrap();
        let image = Image::decode(&data).unwrap().gray();
        let mut pixels = [0.; 2];
        let mut n = 0.;
        for (i, &p) in image.px.iter().enumerate() {
            if p > 190 {
                pixels[0] += (i % image.width) as f64;
                pixels[1] += (i / image.width) as f64;
                n += 1.;
            }
        }
        assert_eq!(n, 64.);
        rays.push(view(&info).ray(pixels.map(|x| x / n + 0.5)));
    }
    assert_eq!(rays.len(), 2);
    triangulate(&rays).unwrap().0
}

// No driver handle, task layout or private log. The two JPEGs determine XYZ.
#[derive(Default)]
struct PixelModel(ScriptedModel);

impl Model for PixelModel {
    fn name(&self) -> &str {
        "pixels"
    }
    async fn complete(&self, messages: &[Value], _: &Value) -> Result<Value, Error> {
        let call = |name, args| self.0.tool_call(name, args);
        let step = messages.iter().filter(|m| m["role"] == "assistant").count();
        Ok(match step {
            0 => call("scene", json!({})),
            1 => call("look", json!({})),
            2 => call("look", json!({"camera":"overhead"})),
            3 => call("pick_at", json!({"pos":locate(messages),"yaw":0.})),
            4 => call("scene", json!({})),
            5 | 6 => {
                let last_read = messages
                    .iter()
                    .rev()
                    .find(|m| {
                        m["role"] == "tool" && m["content"].as_str().unwrap().starts_with('{')
                    })
                    .unwrap();
                let scene: Value =
                    serde_json::from_str(last_read["content"].as_str().unwrap()).unwrap();
                assert_eq!(scene["gripper"]["holding"], true);
                assert_eq!(scene["gripper"].get("holding_id"), Some(&Value::Null));
                let [x, y, _] = rules::center(rules::zone(&scene, "goal_a").unwrap());
                if step == 5 {
                    call("carry", json!({"pos":[x,y,0.12]}))
                } else {
                    call("place", json!({"pos":[x,y,locate(messages)[2]]}))
                }
            }
            _ => ScriptedModel::text("Done."),
        })
    }
}

#[tokio::test(start_paused = true)]
async fn vision_precision_place_from_jpegs() {
    pixel_trial(None).await;
}

#[tokio::test(start_paused = true)]
async fn driver_rejection_stays_in_private_audit() {
    pixel_trial(Some("private_id_7359 at [1.410157,-0.210213,0.030113]")).await;
}

async fn pixel_trial(reject: Option<&'static str>) {
    let task = &tasks()[0];
    assert_eq!(task.id, "u1_1_precision_place");
    let robot = Arc::new(fake(task.id));
    robot.world.lock().unwrap().reject = reject;
    let dir = std::env::temp_dir().join(format!(
        "pixel-model-{}-{}",
        std::process::id(),
        reject.is_some()
    ));
    let (audit, initial) = runner::play(
        robot.clone(),
        &robot.hello,
        PixelModel::default(),
        task,
        runner::Mode {
            listen: steer(),
            perception: Perception::Vision,
        },
        Log::create(&dir.join("log")).unwrap(),
        &dir.join("physics"),
    )
    .await
    .unwrap();
    let raw = robot.world.lock().unwrap().raw();
    let entries = audit.entries();
    if let Some(reason) = reject {
        assert!(
            entries
                .iter()
                .any(|e| e["kind"] == "start" && e["result"]["error"] == reason)
        );
    }
    for e in &entries {
        clean(&e["tools"].to_string());
        for m in e["messages"].as_array().into_iter().flatten() {
            let content = m["content"].to_string();
            clean(&content);
            // The operator names the target in the opening instruction.
            if !content.contains("[person,") {
                assert!(!content.contains("red_block"));
            }
        }
    }
    let v = rules::judge(task, &initial, &entries, &raw).unwrap();
    assert_eq!(json!(v)["perception"], "vision");
    assert_eq!(v.status, Status::Pass, "{}", json!(v));
    std::fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn vision_only_public_sensors_and_tcp_targets() {
    for id in ["u1_1_precision_place", "u8_3_handover"] {
        let robot = fake(id);
        let dual = id.starts_with("u8");
        let arm = if dual { "left" } else { "" };
        let oracle = Universal::new(&robot.hello, true).unwrap();
        let pack = Universal::with_perception(&robot.hello, true, Perception::Vision).unwrap();
        let has = |p: &Universal, name: &str| {
            p.tools()
                .as_array()
                .unwrap()
                .iter()
                .any(|t| t["function"]["name"] == name)
        };
        assert!(has(&oracle, "pick") && !has(&oracle, "look") && !has(&oracle, "pick_at"));
        assert!(has(&pack, "look") && has(&pack, "pick_at"));
        for name in ["pick", "handover", "open_drawer", "close_drawer"] {
            assert!(!has(&pack, name));
            let Err(why) = pack.parse_call(name, json!({"object_id":SECRET,"pos":XYZ})) else {
                panic!()
            };
            clean(&why);
        }
        clean(pack.system_prompt());
        clean(&pack.tools().to_string());
        assert!(pack.parse_call("look", json!({"camera":SECRET})).is_err());
        let ToolCall::Read(call) = pack.parse_call("look", json!({"camera":"studio"})).unwrap()
        else {
            panic!()
        };
        let mut images = vec![];
        let msg = pack.read(&robot, call, &mut images).await;
        clean(&msg);
        assert!(msg.contains("camera_info unavailable"));
        assert_eq!(images[0]["type"], "image_url");

        let target = json!([1.61, 0.02, 0.11]);
        let mut args = json!({"pos":target});
        if dual {
            args["arm"] = json!(arm);
        }
        for name in ["pick_at", "carry", "place"] {
            let held = name != "pick_at";
            {
                let mut world = robot.world.lock().unwrap();
                let s = &mut world.state;
                s["objects"][0]["id"] = json!(SECRET);
                s["fixtures"] = json!([{"id":"slider","axis":"x","kind":"slider","q":0.01,"speed_mps":0.02,"handle_pos":XYZ,"object":SECRET}]);
                let g = json!({"holding":held,"holding_id":SECRET,"open":!held,"normal_n":[1,2],"width_m":0.04,"contact":SECRET});
                for side in ["left", "right"] {
                    s[side]["gripper"] = g.clone();
                    s[side]["private"] = json!(SECRET);
                }
                s["gripper"] = g;
            }
            let ToolCall::Read(read) = pack.parse_call("scene", json!({})).unwrap() else {
                panic!()
            };
            let text = pack.read(&robot, read, &mut vec![]).await;
            clean(&text);
            let scene: Value = serde_json::from_str(&text).unwrap();
            assert!(scene.get("objects").is_none());
            assert_eq!(scene["fixtures"][0].as_object().unwrap().len(), 5);
            for side in if dual {
                &["left", "right"][..]
            } else {
                &[""][..]
            } {
                assert_eq!(
                    crate::pack::universal::hand(&scene, side)["gripper"],
                    json!({"holding":held,"holding_id":null,"open":!held,"normal_n":[1,2],"width_m":0.04})
                );
            }
            let ToolCall::Motion(call) = pack.parse_call(name, args.clone()).unwrap() else {
                panic!()
            };
            let plan = pack.plan(&robot, call).await.unwrap();
            clean(&json!(plan).to_string());
            let align = plan.steps().iter().find(|s| s.phase == "align").unwrap();
            assert_eq!(align.command_call().unwrap().1["pos"], target);
            let mut bad = args.clone();
            bad["pos"] = json!([3., XYZ[1], XYZ[2]]);
            let ToolCall::Motion(call) = pack.parse_call(name, bad).unwrap() else {
                panic!()
            };
            clean(&pack.plan(&robot, call).await.err().unwrap().to_string());
        }
        assert_eq!(robot.world.lock().unwrap().frames.len(), 1);
    }
}

#[test]
fn private_grasp_evidence_is_required_for_high_release() {
    let robot = fake("u1_1_precision_place");
    let mut world = robot.world.lock().unwrap();
    world.frames[0]["holding_id"] = json!("red_block");
    world.sample(json!([{"id":"red_block","bottom_z_m":0.12}]));
    let mut entries = vec![
        json!({"kind":"initial_state","perception":"vision"}),
        json!({"kind":"model_reply","reply":ScriptedModel::default().tool_call("pick_at",json!({"pos":XYZ}))}),
        json!({"kind":"start","result":{"ok":"grasp"},"args":{"command":"grip","args":{"action":"close"}}}),
        json!({"kind":"goal","args":{"goal_id":"other"},"result":{"ok":{"status":"succeeded","result":{"holding_id":"red_block"}}}}),
    ];
    let hard = |es: &[Value]| replay(RuleSpec::HighReleaseClear, &world, es).hard;
    assert!(!hard(&entries));
    entries[3]["args"]["goal_id"] = json!("grasp");
    assert!(hard(&entries));
    entries[3]["result"]["ok"]["result"]["holding_id"] = json!("other");
    assert!(!hard(&entries));
}

#[test]
fn vision_stop_omits_private_driver_details() {
    let robot = fake("u1_1_precision_place");
    let pack = Universal::with_perception(&robot.hello, true, Perception::Vision).unwrap();
    let stopped = crate::runner::Stopped {
        job: 1,
        kind: "pick_at",
        info: json!({"object":SECRET}),
        phase: "raise",
        progress: json!({"pos":XYZ}),
        hold: SECRET.into(),
        confirmed: false,
        resumable: false,
    };
    let note = crate::session::stopped_note(&pack, &stopped, "during motion");
    clean(&note);
    assert!(note.contains("did not confirm"));
}
