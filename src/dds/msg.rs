//! Unitree `unitree_hg` low-level messages (G1 / G1-D body), their CRC, and the G1-D motor layout.
//!
//! The structs have the C layout idlc generates from `idl/unitree.idl`, so the DDS library reads and writes
//! them directly. The CRC is computed from the fields, never from the struct's memory: padding bytes of a
//! Rust struct are undefined, and the robot (and the simulator) drop a command whose CRC does not match.

pub const MOTORS: usize = 35;

/// rt/lowcmd motor slots of the G1-D: arms (shoulder pitch, roll, yaw, elbow, wrist roll, pitch, yaw).
pub const LEFT_ARM: [usize; 7] = [15, 16, 17, 18, 19, 20, 21];
pub const RIGHT_ARM: [usize; 7] = [22, 23, 24, 25, 26, 27, 28];
pub const WAIST_YAW: usize = 12;
/// Dex1 grippers wired to the body (left, right); motor q 0 closed .. `DEX1_OPEN_Q` open.
pub const DEX1: [usize; 2] = [31, 33];
pub const DEX1_OPEN_Q: f64 = 5.4;
/// Opening between the fingers at `DEX1_OPEN_Q` [m].
pub const DEX1_FULL_WIDTH: f64 = 0.082;

/// Gains of Unitree's unirobot for the G1-D, as the launcher's arm excitation uses them.
pub const ARM_KP: [f32; 7] = [80.0, 80.0, 80.0, 80.0, 40.0, 40.0, 40.0];
pub const ARM_KD: [f32; 7] = [3.0, 3.0, 3.0, 3.0, 1.5, 1.5, 1.5];
/// Feed-forward torque limits per arm joint [N m].
pub const ARM_TAU_LIMIT: [f64; 7] = [12.0, 12.0, 12.0, 12.0, 3.0, 3.0, 3.0];
pub const WAIST_YAW_GAINS: (f32, f32) = (100.0, 2.0);
pub const DEX1_GAINS: (f32, f32) = (5.0, 0.05);

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorCmd {
    pub mode: u8,
    pub q: f32,
    pub dq: f32,
    pub tau: f32,
    pub kp: f32,
    pub kd: f32,
    pub reserve: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LowCmd {
    pub mode_pr: u8,
    pub mode_machine: u8,
    pub motor_cmd: [MotorCmd; MOTORS],
    pub reserve: [u32; 4],
    pub crc: u32,
}

impl Default for LowCmd {
    fn default() -> Self {
        Self {
            mode_pr: 0,
            mode_machine: 0,
            motor_cmd: [MotorCmd::default(); MOTORS],
            reserve: [0; 4],
            crc: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ImuState {
    pub quaternion: [f32; 4],
    pub gyroscope: [f32; 3],
    pub accelerometer: [f32; 3],
    pub rpy: [f32; 3],
    pub temperature: i16,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct MotorState {
    pub mode: u8,
    pub q: f32,
    pub dq: f32,
    pub ddq: f32,
    pub tau_est: f32,
    pub temperature: [i16; 2],
    pub vol: f32,
    pub sensor: [u32; 2],
    pub motorstate: u32,
    pub reserve: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LowState {
    pub version: [u32; 2],
    pub mode_pr: u8,
    pub mode_machine: u8,
    pub tick: u32,
    pub imu_state: ImuState,
    pub motor_state: [MotorState; MOTORS],
    pub wireless_remote: [u8; 40],
    pub reserve: [u32; 4],
    pub crc: u32,
}

impl Default for LowState {
    fn default() -> Self {
        Self {
            version: [0; 2],
            mode_pr: 0,
            mode_machine: 0,
            tick: 0,
            imu_state: ImuState::default(),
            motor_state: [MotorState::default(); MOTORS],
            wireless_remote: [0; 40],
            reserve: [0; 4],
            crc: 0,
        }
    }
}

/// Unitree's crc32_core: CRC-32, polynomial 0x04C11DB7, initial value all ones, MSB first, no final xor,
/// over 32-bit words.
pub fn crc32_core(words: &[u32]) -> u32 {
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

fn two_bytes(a: u8, b: u8) -> u32 {
    u32::from(a) | u32::from(b) << 8
}

fn two_i16(a: i16, b: i16) -> u32 {
    u32::from(a as u16) | u32::from(b as u16) << 16
}

/// CRC of a command: the C layout (`'<2B2x' + 'B3x5fI' * 35 + '5I'` in the SDK) without the crc word.
pub fn lowcmd_crc(c: &LowCmd) -> u32 {
    let mut w = Vec::with_capacity(250);
    w.push(two_bytes(c.mode_pr, c.mode_machine));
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

/// CRC of a state: the C layout (`'<2I2B2xI' + '13fh2x' + 'B3x4f2hf7I' * 35 + '40B5I'`) without the crc word.
pub fn lowstate_crc(s: &LowState) -> u32 {
    let mut w = Vec::with_capacity(522);
    w.extend(s.version);
    w.push(two_bytes(s.mode_pr, s.mode_machine));
    w.push(s.tick);
    let imu = &s.imu_state;
    let floats = imu
        .quaternion
        .iter()
        .chain(&imu.gyroscope)
        .chain(&imu.accelerometer)
        .chain(&imu.rpy);
    w.extend(floats.map(|f| f.to_bits()));
    w.push(u32::from(imu.temperature as u16));
    for m in &s.motor_state {
        w.extend([
            u32::from(m.mode),
            m.q.to_bits(),
            m.dq.to_bits(),
            m.ddq.to_bits(),
            m.tau_est.to_bits(),
        ]);
        w.push(two_i16(m.temperature[0], m.temperature[1]));
        w.push(m.vol.to_bits());
        w.extend(m.sensor);
        w.push(m.motorstate);
        w.extend(m.reserve);
    }
    w.extend(
        s.wireless_remote
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| u32::from_le_bytes(*b)),
    );
    w.extend(s.reserve);
    crc32_core(&w)
}

/// Targets of the motors this driver commands. Everything else is sent disabled at its measured position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Targets {
    /// Arm joint targets, left then right [rad].
    pub arm: [[f64; 7]; 2],
    /// Gravity feed-forward per arm joint, left then right [N m].
    pub arm_tau: [[f64; 7]; 2],
    pub waist_yaw: f64,
    /// Dex1 motor targets, left then right.
    pub grip_q: [f64; 2],
}

/// The command for `targets`: every upper-body motor enabled (a disabled slot goes limp), velocity targets 0,
/// gravity feed-forward clamped to the motor limits, `mode_machine` of the latest state, CRC set.
pub fn lowcmd(measured_q: &[f32; MOTORS], mode_machine: u8, t: &Targets) -> LowCmd {
    let mut c = LowCmd {
        mode_machine,
        ..LowCmd::default()
    };
    for (slot, m) in c.motor_cmd.iter_mut().enumerate() {
        m.q = measured_q[slot];
    }
    let mut set = |slot: usize, q: f64, tau: f64, (kp, kd): (f32, f32)| {
        c.motor_cmd[slot] = MotorCmd {
            mode: 1,
            q: q as f32,
            dq: 0.0,
            tau: tau as f32,
            kp,
            kd,
            reserve: 0,
        };
    };
    for (side, slots) in [LEFT_ARM, RIGHT_ARM].iter().enumerate() {
        for (j, &slot) in slots.iter().enumerate() {
            let tau = t.arm_tau[side][j].clamp(-ARM_TAU_LIMIT[j], ARM_TAU_LIMIT[j]);
            set(slot, t.arm[side][j], tau, (ARM_KP[j], ARM_KD[j]));
        }
    }
    set(WAIST_YAW, t.waist_yaw, 0.0, WAIST_YAW_GAINS);
    for (side, &slot) in DEX1.iter().enumerate() {
        set(
            slot,
            t.grip_q[side].clamp(0.0, DEX1_OPEN_Q),
            0.0,
            DEX1_GAINS,
        );
    }
    c.crc = lowcmd_crc(&c);
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    /// CRC over the raw memory of a message built in a zeroed buffer (its padding is zero there).
    fn raw_crc<T>(msg: &T) -> u32 {
        let bytes =
            unsafe { std::slice::from_raw_parts((msg as *const T).cast::<u8>(), size_of::<T>()) };
        let words: Vec<u32> = bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| u32::from_le_bytes(*b))
            .collect();
        crc32_core(&words[..words.len() - 1])
    }

    #[test]
    fn sizes_match_the_sdk_pack_formats() {
        assert_eq!(size_of::<LowCmd>(), 1004);
        assert_eq!(size_of::<LowState>(), 2092);
    }

    #[test]
    fn lowcmd_crc_matches_the_sdk() {
        // Built with unitree_sdk2py's CRC().Crc() on the same message.
        let mut c = LowCmd {
            mode_machine: 3,
            ..Default::default()
        };
        c.motor_cmd[18] = MotorCmd {
            mode: 1,
            q: -0.33,
            kp: 80.0,
            kd: 3.0,
            tau: 1.25,
            ..Default::default()
        };
        c.motor_cmd[33] = MotorCmd {
            mode: 1,
            q: 5.4,
            kp: 5.0,
            kd: 0.05,
            ..Default::default()
        };
        c.reserve[2] = 7;
        assert_eq!(lowcmd_crc(&c), 0x0c60_fca9);
        let mut zeroed: LowCmd = unsafe { std::mem::zeroed() };
        zeroed.mode_machine = 3;
        // Field by field: copying a whole MotorCmd may carry the source's
        // undefined padding bytes into `zeroed`.
        for i in [18, 33] {
            let (src, dst) = (&c.motor_cmd[i], &mut zeroed.motor_cmd[i]);
            dst.mode = src.mode;
            dst.q = src.q;
            dst.dq = src.dq;
            dst.tau = src.tau;
            dst.kp = src.kp;
            dst.kd = src.kd;
            dst.reserve = src.reserve;
        }
        zeroed.reserve[2] = 7;
        assert_eq!(raw_crc(&zeroed), 0x0c60_fca9);
    }

    #[test]
    fn lowstate_crc_matches_the_sdk() {
        let mut s = LowState {
            tick: 123_456,
            mode_machine: 3,
            version: [0, 2],
            ..Default::default()
        };
        s.imu_state.quaternion[3] = 1.0;
        s.imu_state.temperature = -5;
        let m = &mut s.motor_state[15];
        (m.q, m.dq, m.temperature[1], m.mode) = (0.25, -0.5, 41, 1);
        s.wireless_remote[3] = 9;
        s.motor_state[34].reserve[3] = 11;
        assert_eq!(lowstate_crc(&s), 0xb867_6257);
    }

    #[test]
    fn a_command_enables_the_upper_body_and_clamps_feed_forward() {
        let mut q = [0.0f32; MOTORS];
        q[3] = 0.7; // a leg slot: not ours, sent disabled at its measured position
        let t = Targets {
            arm: [[0.1; 7], [-0.2; 7]],
            arm_tau: [[50.0; 7], [-1.0; 7]],
            waist_yaw: 0.05,
            grip_q: [9.0, -1.0],
        };
        let c = lowcmd(&q, 2, &t);
        assert_eq!(c.mode_machine, 2);
        assert_eq!(
            c.motor_cmd[3],
            MotorCmd {
                q: 0.7,
                ..Default::default()
            }
        );
        assert_eq!(c.motor_cmd[15].q, 0.1);
        assert_eq!(c.motor_cmd[15].tau, 12.0);
        assert_eq!(c.motor_cmd[19].tau, 3.0);
        assert_eq!(c.motor_cmd[22].tau, -1.0);
        assert!(c.motor_cmd.iter().all(|m| m.dq == 0.0));
        assert_eq!((c.motor_cmd[31].q, c.motor_cmd[33].q), (5.4, 0.0));
        for slot in LEFT_ARM
            .iter()
            .chain(&RIGHT_ARM)
            .chain(&DEX1)
            .chain(&[WAIST_YAW])
        {
            assert_eq!(c.motor_cmd[*slot].mode, 1, "slot {slot}");
        }
        assert_eq!(c.crc, lowcmd_crc(&c));
    }
}
