//! The DDS link over CycloneDDS 0.10 (libddsc, the library Unitree's SDKs use), with the domain and network
//! interface set exactly like the SDK's `ChannelFactoryInitialize(domain, interface)`.

use std::ffi::{CString, c_char, c_void};
use std::time::{Duration, Instant};

use super::driver::{BodyState, Bus};
use super::msg::{LowCmd, LowState, MotorState, lowstate_crc};
use crate::Error;
use crate::base::Odom;

type Entity = i32;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Point32 {
    x: f32,
    y: f32,
    z: f32,
}

/// geometry_msgs Twist_: linear then angular (x, y, z).
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Twist {
    linear: [f64; 3],
    angular: [f64; 3],
}

/// nav_msgs Odometry_, nested structs flattened (all members are 8-byte aligned after the header's stamp).
#[repr(C)]
struct Odometry {
    stamp_sec: i32,
    stamp_nanosec: u32,
    frame_id: *mut c_char,
    child_frame_id: *mut c_char,
    position: [f64; 3],
    orientation: [f64; 4],
    pose_covariance: [f64; 36],
    twist: Twist,
    twist_covariance: [f64; 36],
}

/// Odometry older than this is not used [s].
const ODOM_STALE: Duration = Duration::from_millis(500);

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

const IGNORELOCAL_PARTICIPANT: i32 = 1;

unsafe extern "C" {
    static unitree_hg_msg_dds__LowCmd__desc: c_void;
    static unitree_hg_msg_dds__LowState__desc: c_void;
    static unitree_hg_msg_dds__MotorState__desc: c_void;
    static geometry_msgs_msg_dds__Point32__desc: c_void;
    static geometry_msgs_msg_dds__Twist__desc: c_void;
    static nav_msgs_msg_dds__Odometry__desc: c_void;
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
    fn dds_return_loan(entity: Entity, buf: *mut *mut c_void, bufsz: i32) -> i32;
    fn dds_delete(e: Entity) -> i32;
    fn dds_create_qos() -> *mut c_void;
    fn dds_qset_ignorelocal(qos: *mut c_void, kind: i32);
    fn dds_delete_qos(qos: *mut c_void);
}

fn check(what: &str, e: Entity) -> Result<Entity, Error> {
    if e > 0 {
        Ok(e)
    } else {
        Err(Error::new(format!("DDS: {what} failed ({e})")))
    }
}

/// Take every waiting sample of a reader into `out`; true if a valid one arrived.
fn take<T>(reader: Entity, out: &mut T, mut accept: impl FnMut(&T) -> bool) -> bool {
    let mut si = SampleInfo::default();
    let mut got = false;
    let mut sample: T = unsafe { std::mem::zeroed() };
    loop {
        let mut p = (&mut sample as *mut T).cast::<c_void>();
        // SAFETY: `sample` has the C layout of the reader's type (idlc output for idl/unitree.idl, fixed-size
        // fields only), so the library deserializes into it without allocating.
        let n = unsafe { dds_take(reader, &mut p, &mut si, 1, 1) };
        if n <= 0 {
            return got;
        }
        if si.valid_data && accept(&sample) {
            // SAFETY: plain data, copied bitwise
            unsafe { std::ptr::copy_nonoverlapping(&sample, out, 1) };
            got = true;
        }
    }
}

/// The newest valid odometry waiting on `reader`. Odometry has strings, so the library loans the samples.
fn take_odom(reader: Entity) -> Option<Odom> {
    let mut newest = None;
    loop {
        let mut p: *mut c_void = std::ptr::null_mut();
        let mut si = SampleInfo::default();
        // SAFETY: a null buffer asks the library to loan one sample; it is returned below.
        let n = unsafe { dds_take(reader, &mut p, &mut si, 1, 1) };
        if n <= 0 {
            return newest;
        }
        if si.valid_data {
            // SAFETY: the loaned sample has the C layout of nav_msgs Odometry_
            let o = unsafe { &*p.cast::<Odometry>() };
            let [x, y, z, w] = o.orientation;
            newest = Some(Odom {
                x: o.position[0],
                y: o.position[1],
                yaw: (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)),
                lin: o.twist.linear[0],
                ang: o.twist.angular[2],
            });
        }
        // SAFETY: returns the loan taken above
        unsafe { dds_return_loan(reader, &mut p, n) };
    }
}

pub struct CycloneBus {
    participant: Entity,
    odom: Entity,
    cmd_vel: Entity,
    cmd_vel_others: Entity,
    cached_odom: Option<(Odom, Instant)>,
    lowstate: Entity,
    lift: Entity,
    waist_pitch: Entity,
    lowcmd_others: Entity,
    lowcmd: Entity,
    state: LowState,
    cached_lift: Option<f64>,
    cached_pitch: Option<f64>,
    bad_crc: u64,
}

// SAFETY: entities are handles into the library, which is thread safe; the bus is used by one thread at a time.
unsafe impl Send for CycloneBus {}

impl CycloneBus {
    pub fn new(domain: u32, iface: &str) -> Result<Self, Error> {
        if iface.contains(['<', '>', '"', '&']) {
            return Err(Error::new("invalid network interface name"));
        }
        let config = CString::new(format!(
            "<CycloneDDS><Domain Id=\"any\"><General><Interfaces><NetworkInterface name=\"{iface}\" \
             priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
        ))
        .map_err(|_| Error::new("invalid network interface name"))?;
        let null = std::ptr::null();
        // SAFETY: FFI with valid C strings and descriptors; every handle is checked.
        unsafe {
            check("create domain", dds_create_domain(domain, config.as_ptr()))?;
            let pp = check(
                "create participant",
                dds_create_participant(domain, null, null),
            )?;
            let topic = |desc: *const c_void, name: &str| {
                let name = CString::new(name).unwrap_or_default();
                check(
                    &format!("topic {name:?}"),
                    dds_create_topic(pp, desc, name.as_ptr(), null, null),
                )
            };
            let reader = |t: Entity, qos: *const c_void| {
                check("create reader", dds_create_reader(pp, t, qos, null))
            };
            let cmd_topic = topic(&unitree_hg_msg_dds__LowCmd__desc, "rt/lowcmd")?;
            let others = dds_create_qos();
            dds_qset_ignorelocal(others, IGNORELOCAL_PARTICIPANT);
            let lowcmd_others = reader(cmd_topic, others);
            let vel_topic = topic(&geometry_msgs_msg_dds__Twist__desc, "rt/cmd_vel_no_limit")?;
            let cmd_vel_others = reader(vel_topic, others);
            dds_delete_qos(others);
            Ok(CycloneBus {
                participant: pp,
                odom: reader(
                    topic(
                        &nav_msgs_msg_dds__Odometry__desc,
                        "rt/slamware_ros_sdk_server_node/odom",
                    )?,
                    null,
                )?,
                cmd_vel: check(
                    "create writer",
                    dds_create_writer(pp, vel_topic, null, null),
                )?,
                cmd_vel_others: cmd_vel_others?,
                cached_odom: None,
                lowstate: reader(
                    topic(&unitree_hg_msg_dds__LowState__desc, "rt/lowstate")?,
                    null,
                )?,
                lift: reader(
                    topic(&geometry_msgs_msg_dds__Point32__desc, "rt/hispeed_state")?,
                    null,
                )?,
                waist_pitch: reader(
                    topic(&unitree_hg_msg_dds__MotorState__desc, "rt/waistpitchstate")?,
                    null,
                )?,
                lowcmd_others: lowcmd_others?,
                lowcmd: check(
                    "create writer",
                    dds_create_writer(pp, cmd_topic, null, null),
                )?,
                state: LowState::default(),
                cached_lift: None,
                cached_pitch: None,
                bad_crc: 0,
            })
        }
    }
}

impl Drop for CycloneBus {
    fn drop(&mut self) {
        // SAFETY: deletes the participant and everything created under it
        unsafe { dds_delete(self.participant) };
    }
}

impl Bus for CycloneBus {
    fn recv(&mut self, timeout: Duration) -> Option<BodyState> {
        let end = Instant::now() + timeout;
        loop {
            let mut p = Point32::default();
            if take(self.lift, &mut p, |_| true) {
                self.cached_lift = Some(f64::from(p.y));
            }
            let mut m = MotorState::default();
            if take(self.waist_pitch, &mut m, |_| true) {
                self.cached_pitch = Some(f64::from(m.q));
            }
            if let Some(o) = take_odom(self.odom) {
                self.cached_odom = Some((o, Instant::now()));
            }
            let mut bad = 0;
            let fresh = take(self.lowstate, &mut self.state, |s| {
                let ok = lowstate_crc(s) == s.crc;
                bad += u64::from(!ok);
                ok
            });
            self.bad_crc += bad;
            if fresh && let (Some(lift), Some(waist_pitch)) = (self.cached_lift, self.cached_pitch)
            {
                let s = &self.state;
                return Some(BodyState {
                    q: s.motor_state.map(|m| m.q),
                    dq: s.motor_state.map(|m| m.dq),
                    tick: s.tick,
                    mode_machine: s.mode_machine,
                    lift,
                    waist_pitch,
                    odom: self
                        .cached_odom
                        .filter(|(_, t)| t.elapsed() < ODOM_STALE)
                        .map(|(o, _)| o),
                });
            }
            if Instant::now() >= end {
                return None;
            }
            std::thread::sleep(Duration::from_micros(500));
        }
    }

    fn send(&mut self, cmd: &LowCmd) -> Result<(), Error> {
        // SAFETY: `cmd` has the C layout of unitree_hg LowCmd_
        let rc = unsafe { dds_write(self.lowcmd, (cmd as *const LowCmd).cast()) };
        if rc == 0 {
            Ok(())
        } else {
            Err(Error::new(format!("DDS: write rt/lowcmd failed ({rc})")))
        }
    }

    fn foreign_commands(&mut self) -> u32 {
        let mut n = 0;
        let mut c = LowCmd::default();
        take(self.lowcmd_others, &mut c, |_| {
            n += 1;
            true
        });
        n
    }

    fn send_base(&mut self, lin: f64, ang: f64) -> Result<(), Error> {
        let t = Twist {
            linear: [lin, 0.0, 0.0],
            angular: [0.0, 0.0, ang],
        };
        // SAFETY: `t` has the C layout of geometry_msgs Twist_
        let rc = unsafe { dds_write(self.cmd_vel, (&t as *const Twist).cast()) };
        if rc == 0 {
            Ok(())
        } else {
            Err(Error::new(format!(
                "DDS: write rt/cmd_vel_no_limit failed ({rc})"
            )))
        }
    }

    fn foreign_base(&mut self) -> u32 {
        let mut n = 0;
        let mut t = Twist::default();
        take(self.cmd_vel_others, &mut t, |_| {
            n += 1;
            true
        });
        n
    }
}
