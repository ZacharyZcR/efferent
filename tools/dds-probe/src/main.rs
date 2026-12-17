//! Phase-1 probe: read rt/lowstate of the simulator over CycloneDDS, and (nudge) move one arm joint a little and hold.
//!   dds-probe read  [--domain 1] [--iface lo] [--secs 5]
//!   dds-probe nudge [--domain 1] [--iface lo] --slot 18 --delta 0.15 [--ramp-ms 1000] [--hold-ms 3000]
use std::ffi::{CString, c_char, c_void};
use std::time::{Duration, Instant};

type Entity = i32;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct MotorCmd {
    mode: u8,
    q: f32,
    dq: f32,
    tau: f32,
    kp: f32,
    kd: f32,
    reserve: u32,
}
#[repr(C)]
#[derive(Clone, Copy)]
struct LowCmd {
    mode_pr: u8,
    mode_machine: u8,
    motor_cmd: [MotorCmd; 35],
    reserve: [u32; 4],
    crc: u32,
}
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Imu {
    quaternion: [f32; 4],
    gyroscope: [f32; 3],
    accelerometer: [f32; 3],
    rpy: [f32; 3],
    temperature: i16,
}
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct MotorState {
    mode: u8,
    q: f32,
    dq: f32,
    ddq: f32,
    tau_est: f32,
    temperature: [i16; 2],
    vol: f32,
    sensor: [u32; 2],
    motorstate: u32,
    reserve: [u32; 4],
}
#[repr(C)]
#[derive(Clone, Copy)]
struct LowState {
    version: [u32; 2],
    mode_pr: u8,
    mode_machine: u8,
    tick: u32,
    imu: Imu,
    motor_state: [MotorState; 35],
    wireless_remote: [u8; 40],
    reserve: [u32; 4],
    crc: u32,
}
#[repr(C)]
#[derive(Default)]
struct SampleInfo {
    sample_state: u32,
    view_state: u32,
    instance_state: u32,
    valid_data: bool,
    source_timestamp: i64,
    instance_handle: u64,
    publication_handle: u64,
    disposed_generation_count: u32,
    no_writers_generation_count: u32,
    sample_rank: u32,
    generation_rank: u32,
    absolute_generation_rank: u32,
}

unsafe extern "C" {
    static unitree_hg_msg_dds__LowCmd__desc: c_void;
    static unitree_hg_msg_dds__LowState__desc: c_void;
    fn dds_create_domain(domain: u32, config: *const c_char) -> Entity;
    fn dds_create_participant(domain: u32, qos: *const c_void, listener: *const c_void) -> Entity;
    fn dds_create_topic(
        pp: Entity,
        desc: *const c_void,
        name: *const c_char,
        qos: *const c_void,
        listener: *const c_void,
    ) -> Entity;
    fn dds_create_reader(
        pp: Entity,
        topic: Entity,
        qos: *const c_void,
        listener: *const c_void,
    ) -> Entity;
    fn dds_create_writer(
        pp: Entity,
        topic: Entity,
        qos: *const c_void,
        listener: *const c_void,
    ) -> Entity;
    fn dds_take(
        reader: Entity,
        buf: *mut *mut c_void,
        si: *mut SampleInfo,
        bufsz: usize,
        maxs: u32,
    ) -> i32;
    fn dds_write(writer: Entity, data: *const c_void) -> i32;
    fn dds_delete(e: Entity) -> i32;
}

/// Unitree's crc32_core: CRC-32 (poly 0x04C11DB7, init all ones, MSB first, no final xor) over 32-bit words.
fn crc32_core(words: &[u32]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &w in words {
        for bit in (0..32).rev() {
            let top = crc & 0x8000_0000 != 0;
            crc <<= 1;
            if top {
                crc ^= 0x04C1_1DB7;
            }
            if w >> bit & 1 != 0 {
                crc ^= 0x04C1_1DB7;
            }
        }
    }
    crc
}

/// CRC of a command, packed field by field with zero padding like the SDK (`'<2B2x' + 'B3x5fI' * 35 + '5I'`):
/// the padding bytes of a Rust struct are not defined, and the simulator drops a command whose CRC does not match.
fn lowcmd_crc(c: &LowCmd) -> u32 {
    let mut w = vec![u32::from(c.mode_pr) | u32::from(c.mode_machine) << 8];
    for m in &c.motor_cmd {
        w.extend([
            u32::from(m.mode),
            m.q.to_bits(),
            m.dq.to_bits(),
            m.tau.to_bits(),
            m.kp.to_bits(),
            m.kd.to_bits(),
            m.reserve,
        ]);
    }
    w.extend(c.reserve);
    crc32_core(&w)
}

/// The words the CRC covers: the C layout of the message without its last word (the crc itself). Only for a
/// message the DDS library wrote into a zeroed buffer (padding stays zero), i.e. a received state.
fn crc_of<T>(msg: &T) -> u32 {
    let bytes =
        unsafe { std::slice::from_raw_parts((msg as *const T).cast::<u8>(), size_of::<T>()) };
    let words: Vec<u32> = bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_le_bytes(*c))
        .collect();
    crc32_core(&words[..words.len() - 1])
}

struct Dds {
    pp: Entity,
}

impl Dds {
    fn new(domain: u32, iface: &str) -> Self {
        let cfg = CString::new(format!(
            "<CycloneDDS><Domain Id=\"any\"><General><Interfaces><NetworkInterface name=\"{iface}\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
        )).unwrap();
        unsafe {
            let d = dds_create_domain(domain, cfg.as_ptr());
            assert!(d > 0, "dds_create_domain: {d}");
            let pp = dds_create_participant(domain, std::ptr::null(), std::ptr::null());
            assert!(pp > 0, "dds_create_participant: {pp}");
            Self { pp }
        }
    }
    fn topic(&self, desc: *const c_void, name: &str) -> Entity {
        let n = CString::new(name).unwrap();
        let t = unsafe {
            dds_create_topic(
                self.pp,
                desc,
                n.as_ptr(),
                std::ptr::null(),
                std::ptr::null(),
            )
        };
        assert!(t > 0, "dds_create_topic {name}: {t}");
        t
    }
}

fn take_state(reader: Entity, out: &mut LowState) -> bool {
    let mut si = SampleInfo::default();
    let mut got = false;
    loop {
        let mut p = (out as *mut LowState).cast::<c_void>();
        let n = unsafe { dds_take(reader, &mut p, &mut si, 1, 1) };
        if n <= 0 {
            return got;
        }
        got |= si.valid_data;
    }
}

const ARM_KP: [f32; 7] = [80.0, 80.0, 80.0, 80.0, 40.0, 40.0, 40.0];
const ARM_KD: [f32; 7] = [3.0, 3.0, 3.0, 3.0, 1.5, 1.5, 1.5];

/// Every upper-body motor enabled (an unused slot would go limp), the others off at their measured position.
fn lowcmd(st: &LowState, target: &[f32; 35]) -> LowCmd {
    let mut c = LowCmd {
        mode_pr: 0,
        mode_machine: st.mode_machine,
        motor_cmd: [MotorCmd::default(); 35],
        reserve: [0; 4],
        crc: 0,
    };
    for (i, m) in c.motor_cmd.iter_mut().enumerate() {
        m.q = st.motor_state[i].q;
        let gains = match i {
            15..=28 => Some((ARM_KP[(i - 15) % 7], ARM_KD[(i - 15) % 7])),
            12 => Some((100.0, 2.0)),     // waist yaw
            31 | 33 => Some((5.0, 0.05)), // Dex1, wired to the body lowcmd on the G1-D
            _ => None,
        };
        if let Some((kp, kd)) = gains {
            *m = MotorCmd {
                mode: 1,
                q: target[i],
                kp,
                kd,
                ..Default::default()
            };
        }
    }
    c.crc = lowcmd_crc(&c);
    c
}

fn arg<T: std::str::FromStr>(args: &[String], name: &str, default: T) -> T {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

fn fmt(q: &[f32]) -> String {
    q.iter()
        .map(|v| format!("{v:+.3}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mode = args.get(1).map(String::as_str).unwrap_or("read");
    let domain: u32 = arg(&args, "--domain", 1);
    let iface: String = arg(&args, "--iface", "lo".to_string());
    let dds = Dds::new(domain, &iface);
    let st_topic = dds.topic(
        unsafe { &unitree_hg_msg_dds__LowState__desc },
        "rt/lowstate",
    );
    let reader = unsafe { dds_create_reader(dds.pp, st_topic, std::ptr::null(), std::ptr::null()) };
    assert!(reader > 0);
    let mut st: LowState = unsafe { std::mem::zeroed() };

    let t0 = Instant::now();
    while !take_state(reader, &mut st) {
        assert!(
            t0.elapsed() < Duration::from_secs(10),
            "no rt/lowstate within 10 s"
        );
        std::thread::sleep(Duration::from_millis(1));
    }
    println!(
        "first rt/lowstate after {:?}; crc {} (ours {:#x}, sim {:#x}); mode_machine {}",
        t0.elapsed(),
        if crc_of(&st) == st.crc {
            "ok"
        } else {
            "MISMATCH"
        },
        crc_of(&st),
        st.crc,
        st.mode_machine
    );

    if mode == "watch" {
        // Read only: print each time the arms start or stop moving (max |dq| over 15..28 against 0.05 rad/s).
        let secs: f64 = arg(&args, "--secs", 600.0);
        let t1 = Instant::now();
        let mut moving = None;
        while t1.elapsed().as_secs_f64() < secs {
            if !take_state(reader, &mut st) {
                std::thread::sleep(Duration::from_micros(200));
                continue;
            }
            let speed = st.motor_state[15..29]
                .iter()
                .map(|m| m.dq.abs())
                .fold(0.0, f32::max);
            let now = speed > 0.05;
            if moving != Some(now) {
                let unix_ms = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap()
                    .as_millis();
                println!(
                    "{unix_ms} tick {} {} max|dq| {speed:.3}",
                    st.tick,
                    if now { "moving" } else { "still" }
                );
                moving = Some(now);
            }
        }
        return;
    }

    if mode == "read" {
        let secs: f64 = arg(&args, "--secs", 5.0);
        let (t1, tick0) = (Instant::now(), st.tick);
        let (mut n, mut bad, mut gaps, mut last) = (0u32, 0u32, Vec::new(), Instant::now());
        while t1.elapsed().as_secs_f64() < secs {
            if take_state(reader, &mut st) {
                n += 1;
                if crc_of(&st) != st.crc {
                    bad += 1;
                }
                gaps.push(last.elapsed().as_secs_f64() * 1e3);
                last = Instant::now();
            } else {
                std::thread::sleep(Duration::from_micros(200));
            }
        }
        gaps.sort_by(f64::total_cmp);
        let wall = t1.elapsed().as_secs_f64();
        println!(
            "{n} msgs in {wall:.1} s = {:.0} Hz wall; crc bad {bad}; gap p50 {:.1} ms p99 {:.1} ms; sim {} ms -> rtf {:.2}",
            n as f64 / wall,
            gaps[gaps.len() / 2],
            gaps[gaps.len() * 99 / 100],
            st.tick - tick0,
            (st.tick - tick0) as f64 / 1e3 / wall
        );
        let q: Vec<f32> = st.motor_state.iter().map(|m| m.q).collect();
        println!(
            "left arm 15..21  {}\nright arm 22..28 {}\nwaist 12..14 {}  dex1 31 {:+.3} 33 {:+.3}",
            fmt(&q[15..22]),
            fmt(&q[22..29]),
            fmt(&q[12..15]),
            q[31],
            q[33]
        );
        return;
    }

    // nudge: ramp one slot by delta over ramp-ms of SIM time, hold for hold-ms, then stop publishing and watch.
    let slot: usize = arg(&args, "--slot", 18);
    let delta: f32 = arg(&args, "--delta", 0.15);
    let (ramp_ms, hold_ms): (u32, u32) =
        (arg(&args, "--ramp-ms", 1000), arg(&args, "--hold-ms", 3000));
    assert!(
        (15..=28).contains(&slot) && delta.abs() <= 0.3,
        "only an arm slot, at most 0.3 rad"
    );
    let cmd_topic = dds.topic(unsafe { &unitree_hg_msg_dds__LowCmd__desc }, "rt/lowcmd");
    let writer =
        unsafe { dds_create_writer(dds.pp, cmd_topic, std::ptr::null(), std::ptr::null()) };
    assert!(writer > 0);
    std::thread::sleep(Duration::from_millis(500)); // let discovery match the simulator's reader
    take_state(reader, &mut st);
    let q0: [f32; 35] = std::array::from_fn(|i| st.motor_state[i].q);
    let tick0 = st.tick;
    println!("start tick {tick0}, slot {slot} q0 {:+.4}", q0[slot]);
    let mut next_print = 0;
    let mut max_dev = 0f32;
    let (mut sent, t1) = (0u32, Instant::now());
    loop {
        take_state(reader, &mut st);
        let t = st.tick.wrapping_sub(tick0);
        if t > ramp_ms + hold_ms {
            break;
        }
        let mut target = q0;
        target[slot] = q0[slot] + delta * (t as f32 / ramp_ms as f32).min(1.0);
        let c = lowcmd(&st, &target);
        let rc = unsafe { dds_write(writer, (&c as *const LowCmd).cast()) };
        assert!(rc == 0, "dds_write: {rc}");
        sent += 1;
        let dev = (15..=28)
            .filter(|&i| i != slot)
            .map(|i| (st.motor_state[i].q - q0[i]).abs())
            .fold(0f32, f32::max);
        if t > ramp_ms {
            max_dev = max_dev.max(dev);
        }
        if t >= next_print {
            println!(
                "sim {t:5} ms  target {:+.4}  measured {:+.4}  err {:+.4}  other arm joints max |dq0| {dev:.4}",
                target[slot],
                st.motor_state[slot].q,
                target[slot] - st.motor_state[slot].q
            );
            next_print += 500;
        }
        std::thread::sleep(Duration::from_millis(5)); // ~200 Hz wall
    }
    println!(
        "sent {sent} lowcmd in {:.1} s wall; during hold: other arm joints max deviation {max_dev:.4} rad",
        t1.elapsed().as_secs_f64()
    );
    // Stopped publishing: the simulator keeps applying the last command. Watch for 2 s sim time.
    let tick1 = st.tick;
    while st.tick.wrapping_sub(tick1) < 2000 {
        take_state(reader, &mut st);
        std::thread::sleep(Duration::from_millis(5));
    }
    println!(
        "2 s after the last lowcmd: slot {slot} {:+.4} (target {:+.4})",
        st.motor_state[slot].q,
        q0[slot] + delta
    );
    unsafe {
        dds_delete(dds.pp);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lowcmd_crc_matches_the_c_layout_with_zero_padding() {
        let mut c: LowCmd = unsafe { std::mem::zeroed() };
        c.mode_machine = 3;
        c.motor_cmd[18] = MotorCmd {
            mode: 1,
            q: -0.33,
            kp: 80.0,
            kd: 3.0,
            ..Default::default()
        };
        // the zeroed buffer was written field by field: its padding is still zero
        assert_eq!(size_of::<LowCmd>(), 1004);
        assert_eq!(lowcmd_crc(&c), crc_of(&c));
    }
}
