#![cfg_attr(not(test), no_std)]

pub trait Scalar: Copy + PartialOrd + 'static {
    const ZERO: Self;
    const HALF: Self;
    const ONE: Self;
    const TWO: Self;
    const GRAVITY: Self;
    const MIN_H: Self;
    const ANKLE_Z: Self;
    const EPS6: Self;
    const QUIET_TOL: Self;

    fn from_f64(v: f64) -> Self;
    fn from_u32(v: u32) -> Self;
    fn to_f64(self) -> f64;
    fn add(self, r: Self) -> Self;
    fn sub(self, r: Self) -> Self;
    fn mul(self, r: Self) -> Self;
    fn div(self, r: Self) -> Self;
    fn neg(self) -> Self;
    fn abs(self) -> Self;
    fn is_finite(self) -> bool;
    fn sqrt(self) -> Self;
    fn copysign(self, sign: Self) -> Self;
    fn min(self, r: Self) -> Self;
    fn max(self, r: Self) -> Self;
    fn clamp(self, lo: Self, hi: Self) -> Self {
        if self < lo {
            lo
        } else if self > hi {
            hi
        } else {
            self
        }
    }
    fn signum_zero(self) -> Self {
        if self > Self::ZERO {
            Self::ONE
        } else if self < Self::ZERO {
            Self::ONE.neg()
        } else {
            Self::ZERO
        }
    }
}

impl Scalar for f64 {
    const ZERO: Self = 0.0;
    const HALF: Self = 0.5;
    const ONE: Self = 1.0;
    const TWO: Self = 2.0;
    const GRAVITY: Self = 9.81;
    const MIN_H: Self = 0.3;
    const ANKLE_Z: Self = 0.08;
    const EPS6: Self = 1e-6;
    const QUIET_TOL: Self = 0.02 * core::f64::consts::PI / 180.0;

    #[inline] fn from_f64(v: f64) -> Self { v }
    #[inline] fn from_u32(v: u32) -> Self { v as f64 }
    #[inline] fn to_f64(self) -> f64 { self }
    #[inline] fn add(self, r: Self) -> Self { self + r }
    #[inline] fn sub(self, r: Self) -> Self { self - r }
    #[inline] fn mul(self, r: Self) -> Self { self * r }
    #[inline] fn div(self, r: Self) -> Self { self / r }
    #[inline] fn neg(self) -> Self { -self }
    #[inline] fn abs(self) -> Self { f64::abs(self) }
    #[inline] fn is_finite(self) -> bool { f64::is_finite(self) }
    #[inline] fn min(self, r: Self) -> Self { if self < r { self } else { r } }
    #[inline] fn max(self, r: Self) -> Self { if self > r { self } else { r } }
    #[inline] fn copysign(self, sign: Self) -> Self { f64::copysign(self, sign) }
    #[inline]
    fn sqrt(self) -> Self {
        if !(self > 0.0) {
            return 0.0;
        }
        // IEEE-754 bit-hack initial estimate + 5 Newton-Raphson iterations -> full f64 precision
        let mut x = f64::from_bits((self.to_bits() >> 1) + (0x3ff0_0000_0000_0000 >> 1));
        for _ in 0..5 {
            x = 0.5 * (x + self / x);
        }
        x
    }
}

impl Scalar for f32 {
    const ZERO: Self = 0.0;
    const HALF: Self = 0.5;
    const ONE: Self = 1.0;
    const TWO: Self = 2.0;
    const GRAVITY: Self = 9.81;
    const MIN_H: Self = 0.3;
    const ANKLE_Z: Self = 0.08;
    const EPS6: Self = 1e-6;
    const QUIET_TOL: Self = (0.02 * core::f64::consts::PI / 180.0) as f32;

    #[inline] fn from_f64(v: f64) -> Self { v as f32 }
    #[inline] fn from_u32(v: u32) -> Self { v as f32 }
    #[inline] fn to_f64(self) -> f64 { self as f64 }
    #[inline] fn add(self, r: Self) -> Self { self + r }
    #[inline] fn sub(self, r: Self) -> Self { self - r }
    #[inline] fn mul(self, r: Self) -> Self { self * r }
    #[inline] fn div(self, r: Self) -> Self { self / r }
    #[inline] fn neg(self) -> Self { -self }
    #[inline] fn abs(self) -> Self { f32::abs(self) }
    #[inline] fn is_finite(self) -> bool { f32::is_finite(self) }
    #[inline] fn min(self, r: Self) -> Self { if self < r { self } else { r } }
    #[inline] fn max(self, r: Self) -> Self { if self > r { self } else { r } }
    #[inline] fn copysign(self, sign: Self) -> Self { f32::copysign(self, sign) }
    #[inline]
    fn sqrt(self) -> Self {
        if !(self > 0.0) {
            return 0.0;
        }
        let mut x = f32::from_bits((self.to_bits() >> 1) + (0x3f80_0000 >> 1));
        for _ in 0..4 {
            x = 0.5 * (x + self / x);
        }
        x
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Gains<T: Scalar> {
    pub cp_gain: T,
    pub cp_gain_x: T,
    pub cp_ki: T,
    pub cp_imax: T,
    pub bal_tau: T,
    pub dob_tau: T,
    pub dob_tau_ss: T,
    pub dob_max: T,
    pub cop_margin_y: T,
    pub cop_limit_x: T,
    pub cop_hip: T,
    pub hip_gain: T,
    pub hip_rate: T,
    pub hip_leak: T,
    pub hip_max: T,
    pub hip_slew: T,
    pub ankle_quiet: T,
    pub ankle_blend: T,
    pub lock_release_v: T,
    pub lock_still_v: T,
    pub lock_release_d: T, // < 0 means None
    pub roll_kp: T,
    pub roll_ki: T,
    pub roll_kd: T,
    pub roll_max: T,
    pub roll_slew: T,
    pub ss_kp: T,
    pub ss_ki: T,
    pub ss_slew: T,
    pub swing_clear: T,
    pub swing_roll_tau: T,
    pub ss_ankle_torque: bool,
    pub bal_start_ms: u32,
    pub sole_half: [T; 2],
    pub ground_load: T,
    pub lat_ff: bool,
    pub lean: bool,
    pub lean_tau: T,
    pub lean_tau_x: T,
    pub lean_max: T,
    pub lean_dead: T,
    pub lean_stagger: T,
    pub lean_slew: T,
    pub lean_lateral: bool,
    pub head_imu_gain: T,
    pub com_deadband: T,
    pub k_both_pitch: T,
    pub tau_lin_pitch: T,
    pub k_both_roll: T,
    pub tau_lin_roll: T,
    pub leg: T,
}

impl<T: Scalar> Gains<T> {
    pub fn defaults(k_both_pitch: T, tau_lin_pitch: T, k_both_roll: T, tau_lin_roll: T, leg: T) -> Self {
        let deg = core::f64::consts::PI / 180.0;
        let f = T::from_f64;
        Self {
            cp_gain: f(1.0),
            cp_gain_x: f(0.5),
            cp_ki: f(0.5),
            cp_imax: f(0.12),
            bal_tau: f(0.03),
            dob_tau: f(0.08),
            dob_tau_ss: f(0.25),
            dob_max: f(0.15),
            cop_margin_y: f(0.03),
            cop_limit_x: f(0.04),
            cop_hip: f(0.04),
            hip_gain: f(0.0),
            hip_rate: f(0.0),
            hip_leak: f(0.2),
            hip_max: f(25.0 * deg),
            hip_slew: f(0.35),
            ankle_quiet: f(1.0),
            ankle_blend: f(0.3),
            lock_release_v: f(0.08),
            lock_still_v: f(0.02),
            lock_release_d: f(0.02),
            roll_kp: f(0.2),
            roll_ki: f(0.5),
            roll_kd: f(0.2),
            roll_max: f(20.0 * deg),
            roll_slew: f(0.15),
            ss_kp: f(1.5),
            ss_ki: f(1.0),
            ss_slew: f(0.5),
            swing_clear: f(3.0 * deg),
            swing_roll_tau: f(0.5),
            ss_ankle_torque: false,
            bal_start_ms: 500,
            sole_half: [f(0.05), f(0.13)],
            ground_load: f(0.05),
            lat_ff: false,
            lean: true,
            lean_tau: f(0.4),
            lean_tau_x: f(1.5),
            lean_max: f(0.08),
            lean_dead: f(0.02),
            lean_stagger: f(0.04),
            lean_slew: f(0.1),
            lean_lateral: true,
            head_imu_gain: f(0.0),
            com_deadband: f(0.0),
            k_both_pitch,
            tau_lin_pitch,
            k_both_roll,
            tau_lin_roll,
            leg,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Inputs<T: Scalar> {
    pub dt: T,
    pub tick: u32, // 1 ms integer tick counter (wrapping arithmetic, no f32 time drift)
    pub mass: T,
    pub balance_enabled: bool,
    pub still_gate: bool,
    pub stage_b_ds: bool,
    pub swing: i8, // -1=None, 0=L, 1=R
    pub swing_land: bool,
    pub swing_parallel: bool,
    pub swing_ik: bool,
    pub com: [T; 3],
    pub e: [T; 2],
    pub sole_pos: [[T; 3]; 2],
    pub sole_on: [bool; 2],
    pub foot_pos_xy: [[T; 2]; 2],
    pub loads: [T; 2],
    pub cop_meas: [T; 2],
    pub cop_valid: bool,
    pub head_gyro_xy: [T; 2],
    pub roll_i_delta: T, // planner lateral shift increment per tick (-dx / big)
}

#[derive(Clone, Copy, Debug)]
pub struct Outputs<T: Scalar> {
    pub ankle_off: [T; 2],
    pub ankle_offset: T,
    pub ankle_roll_valid: [bool; 2],
    pub ankle_roll: [T; 2],
    pub hip_lean: T,
    pub hip_shift: T,
    pub hip_roll_cmd: [T; 2],
    pub lean_xy: [T; 2],
    pub lean_q: T,
    pub com_share: [T; 2],
    pub cop_cmd: [T; 2],
    pub com_f: [T; 2],
    pub com_v: [T; 2],
    pub still: T,
    pub quiet: T,
    pub fault: bool,
    pub fault_age_ticks: u32,
    pub load_fault: [bool; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct BalanceLoop<T: Scalar> {
    pub g: Gains<T>,
    pub com_f_init: bool,
    pub start_tick_init: bool,
    pub start_tick: u32,
    pub last_good_tick_init: bool,
    pub last_good_tick: u32,
    pub fault_age_ticks: u32,
    pub com_f: [T; 2],
    pub e_prev: [T; 2],
    pub com_v: [T; 2],
    pub v_prev: [T; 2],
    pub dist: [T; 2],
    pub dist_ref: [T; 2],
    pub lean: [T; 2],
    pub lean_q: T,
    pub cp_i: [T; 2],
    pub ank_w: [T; 2],
    pub load_f: [T; 2],
    pub quiet_ticks: u32,
    pub still_ticks: u32,
    pub quiet: T,
    pub still: T,
    pub off_prev: T,
    pub hip_i: T,
    pub roll_i: T,
    pub ss_i: T,
    pub shift_hold: T,
    pub swing_free: bool,
    pub swing_roll_f_init: bool,
    pub swing_roll_f: T,
    pub single_prev: bool,
    pub out: Outputs<T>,
}

impl<T: Scalar> BalanceLoop<T> {
    pub fn new(g: Gains<T>, mass: T, pre_ankle_offset: T) -> Self {
        let mut s = Self {
            g,
            com_f_init: false,
            start_tick_init: false,
            start_tick: 0,
            last_good_tick_init: false,
            last_good_tick: 0,
            fault_age_ticks: 0,
            com_f: [T::ZERO; 2],
            e_prev: [T::ZERO; 2],
            com_v: [T::ZERO; 2],
            v_prev: [T::ZERO; 2],
            dist: [T::ZERO; 2],
            dist_ref: [T::ZERO; 2],
            lean: [T::ZERO; 2],
            lean_q: T::ZERO,
            cp_i: [T::ZERO; 2],
            ank_w: [T::ONE, T::ONE],
            load_f: [T::HALF.mul(mass).mul(T::GRAVITY); 2],
            quiet_ticks: 0,
            still_ticks: 0,
            quiet: T::ZERO,
            still: T::ZERO,
            off_prev: pre_ankle_offset,
            hip_i: T::ZERO,
            roll_i: T::ZERO,
            ss_i: T::ZERO,
            shift_hold: T::ZERO,
            swing_free: false,
            swing_roll_f_init: false,
            swing_roll_f: T::ZERO,
            single_prev: false,
            out: Outputs {
                ankle_off: [pre_ankle_offset, pre_ankle_offset],
                ankle_offset: pre_ankle_offset,
                ankle_roll_valid: [true, true],
                ankle_roll: [T::ZERO, T::ZERO],
                hip_lean: T::ZERO,
                hip_shift: T::ZERO,
                hip_roll_cmd: [T::ZERO, T::ZERO],
                lean_xy: [T::ZERO, T::ZERO],
                lean_q: T::ZERO,
                com_share: [T::HALF, T::HALF],
                cop_cmd: [T::ZERO, T::ZERO],
                com_f: [T::ZERO, T::ZERO],
                com_v: [T::ZERO, T::ZERO],
                still: T::ZERO,
                quiet: T::ZERO,
                fault: false,
                fault_age_ticks: 0,
                load_fault: [false, false],
            },
        };
        s.reset(mass, pre_ankle_offset);
        s
    }

    pub fn reset(&mut self, mass: T, pre_ankle_offset: T) {
        self.com_f_init = false;
        self.start_tick_init = false;
        self.start_tick = 0;
        self.last_good_tick_init = false;
        self.last_good_tick = 0;
        self.fault_age_ticks = 0;
        self.com_f = [T::ZERO; 2];
        self.e_prev = [T::ZERO; 2];
        self.com_v = [T::ZERO; 2];
        self.v_prev = [T::ZERO; 2];
        self.dist = [T::ZERO; 2];
        self.dist_ref = [T::ZERO; 2];
        self.lean = [T::ZERO; 2];
        self.lean_q = T::ZERO;
        self.cp_i = [T::ZERO; 2];
        self.ank_w = [T::ONE, T::ONE];
        self.load_f = [T::HALF.mul(mass).mul(T::GRAVITY); 2];
        self.quiet_ticks = 0;
        self.still_ticks = 0;
        self.quiet = T::ZERO;
        self.still = T::ZERO;
        self.off_prev = pre_ankle_offset;
        self.hip_i = T::ZERO;
        self.roll_i = T::ZERO;
        self.ss_i = T::ZERO;
        self.shift_hold = T::ZERO;
        self.swing_free = false;
        self.swing_roll_f_init = false;
        self.swing_roll_f = T::ZERO;
        self.single_prev = false;
        self.out = Outputs {
            ankle_off: [pre_ankle_offset, pre_ankle_offset],
            ankle_offset: pre_ankle_offset,
            ankle_roll_valid: [true, true],
            ankle_roll: [T::ZERO, T::ZERO],
            hip_lean: T::ZERO,
            hip_shift: T::ZERO,
            hip_roll_cmd: [T::ZERO, T::ZERO],
            lean_xy: [T::ZERO, T::ZERO],
            lean_q: T::ZERO,
            com_share: [T::HALF, T::HALF],
            cop_cmd: [T::ZERO, T::ZERO],
            com_f: [T::ZERO, T::ZERO],
            com_v: [T::ZERO, T::ZERO],
            still: T::ZERO,
            quiet: T::ZERO,
            fault: false,
            fault_age_ticks: 0,
            load_fault: [false, false],
        };
    }

    #[inline]
    fn torque_to_angle(k_both: T, tau_lin: T, tau: T) -> T {
        let a = tau.abs();
        if a <= tau_lin {
            tau.div(k_both)
        } else {
            let off = tau_lin.div(k_both).add((a.sub(tau_lin)).div(k_both.mul(T::HALF)));
            off.copysign(tau)
        }
    }

    pub fn step(&mut self, inp: &Inputs<T>) -> Outputs<T> {
        if inp.roll_i_delta.is_finite() {
            self.roll_i = self.roll_i.add(inp.roll_i_delta);
        }
        let finite = inp.dt.is_finite()
            && inp.dt > T::ZERO
            && inp.mass.is_finite()
            && inp.mass > T::ZERO
            && inp.roll_i_delta.is_finite()
            && inp.com[0].is_finite()
            && inp.com[1].is_finite()
            && inp.com[2].is_finite()
            && inp.e[0].is_finite()
            && inp.e[1].is_finite()
            && inp.sole_pos[0][0].is_finite()
            && inp.sole_pos[0][1].is_finite()
            && inp.sole_pos[1][0].is_finite()
            && inp.sole_pos[1][1].is_finite()
            && inp.foot_pos_xy[0][0].is_finite()
            && inp.foot_pos_xy[0][1].is_finite()
            && inp.foot_pos_xy[1][0].is_finite()
            && inp.foot_pos_xy[1][1].is_finite();
        if !finite {
            self.fault_age_ticks = self.fault_age_ticks.saturating_add(1);
            self.out.fault = true;
            self.out.fault_age_ticks = self.fault_age_ticks;
            return self.out;
        }
        self.fault_age_ticks = 0;
        self.out.fault = false;
        self.out.fault_age_ticks = 0;

        let dt = inp.dt;
        if !self.start_tick_init {
            self.start_tick = inp.tick;
            self.start_tick_init = true;
        }
        let elapsed_ms = inp.tick.wrapping_sub(self.start_tick);
        let gap_ticks = if self.last_good_tick_init {
            inp.tick.wrapping_sub(self.last_good_tick).max(1)
        } else {
            1
        };
        self.last_good_tick = inp.tick;
        self.last_good_tick_init = true;

        // If ticks were missed or a sensor gap just ended, use elapsed dt_gap for finite-difference velocity
        // and re-seed v_prev so differentiation does not spike on recovery.
        let dt_eff = if gap_ticks > 1 {
            dt.mul(T::from_u32(gap_ticks))
        } else {
            dt
        };

        if !self.com_f_init {
            self.com_f = inp.e;
            self.e_prev = [inp.com[0], inp.com[1]];
            self.com_f_init = true;
        }
        let a = dt.div(self.g.bal_tau.add(dt));
        let a_eff = dt_eff.div(self.g.bal_tau.add(dt_eff));
        let one_m_a = T::ONE.sub(a_eff);
        for k in 0..2 {
            self.com_v[k] = one_m_a.mul(self.com_v[k]).add(a_eff.mul(inp.com[k].sub(self.e_prev[k])).div(dt_eff));
            self.e_prev[k] = inp.com[k];
            self.com_f[k] = self.com_f[k].add(a_eff.mul(inp.e[k].sub(self.com_f[k])));
        }
        if gap_ticks > 1 {
            self.v_prev = self.com_v;
        }
        self.out.com_f = self.com_f;
        self.out.com_v = self.com_v;

        if !(inp.balance_enabled && elapsed_ms >= self.g.bal_start_ms) {
            if inp.still_gate {
                let v = self.com_v[0].mul(self.com_v[0]).add(self.com_v[1].mul(self.com_v[1])).sqrt();
                if v > self.g.lock_release_v {
                    self.still_ticks = 0;
                    self.still = T::ZERO;
                } else if v < self.g.lock_still_v {
                    self.still_ticks = self.still_ticks.saturating_add(1);
                    self.still = T::from_u32(self.still_ticks).mul(dt);
                }
                self.out.still = self.still;
            }
            return self.out;
        }

        let mut n_grounded = 0usize;
        for i in 0..2 {
            if inp.swing == i as i8 {
                self.ank_w[i] = T::ZERO;
            } else {
                self.ank_w[i] = T::ONE.min(self.ank_w[i].add(dt.div(self.g.ankle_blend)));
            }
            if inp.sole_on[i] {
                n_grounded += 1;
            }
        }
        if n_grounded == 0 {
            return self.out;
        }

        let mass = inp.mass;
        let ref_xy = [inp.com[0].sub(inp.e[0]), inp.com[1].sub(inp.e[1])];
        let h = T::MIN_H.max(inp.com[2].sub(T::ANKLE_Z));
        let omega = T::GRAVITY.div(h).sqrt();
        let acc = [
            self.com_v[0].sub(self.v_prev[0]).div(dt_eff),
            self.com_v[1].sub(self.v_prev[1]).div(dt_eff),
        ];
        self.v_prev = self.com_v;

        let mut load_ok = [false; 2];
        for i in 0..2 {
            if inp.loads[i].is_finite() {
                load_ok[i] = true;
                self.out.load_fault[i] = false;
                self.load_f[i] = self.load_f[i].add(a.mul(inp.loads[i].sub(self.load_f[i])));
            } else {
                self.out.load_fault[i] = true;
            }
        }
        if inp.cop_valid && inp.cop_meas[0].is_finite() && inp.cop_meas[1].is_finite() {
            let dob_tau = if n_grounded == 1 { self.g.dob_tau_ss } else { self.g.dob_tau };
            let b = dt.div(dob_tau.add(dt));
            let om2 = omega.mul(omega);
            for k in 0..2 {
                let resid = acc[k].div(om2).sub(self.com_f[k].sub(inp.cop_meas[k].sub(ref_xy[k])));
                self.dist[k] = self.dist[k].add(b.mul(resid.sub(self.dist[k]))).clamp(self.g.dob_max.neg(), self.g.dob_max);
            }
        }

        let use_db = self.g.com_deadband != T::ZERO && n_grounded == 2 && inp.swing < 0;
        let com_eff = if use_db {
            [
                self.com_f[0].signum_zero().mul(T::ZERO.max(self.com_f[0].abs().sub(self.g.com_deadband))),
                self.com_f[1].signum_zero().mul(T::ZERO.max(self.com_f[1].abs().sub(self.g.com_deadband))),
            ]
        } else {
            self.com_f
        };
        let mut cp = [
            com_eff[0].add(self.dist[0]).add(self.com_v[0].div(omega)),
            com_eff[1].add(self.dist[1]).add(self.com_v[1].div(omega)),
        ];
        if self.g.head_imu_gain != T::ZERO && inp.head_gyro_xy[0].is_finite() && inp.head_gyro_xy[1].is_finite() {
            cp[0] = cp[0].add(self.g.head_imu_gain.mul(inp.head_gyro_xy[1]));
            cp[1] = cp[1].sub(self.g.head_imu_gain.mul(inp.head_gyro_xy[0]));
        }

        if self.g.lean {
            let kx = dt.div(self.g.lean_tau_x.add(dt));
            let ky = dt.div(self.g.lean_tau.add(dt));
            self.lean[0] = self.lean[0].add(kx.mul(self.dist[0].sub(self.lean[0]))).clamp(self.g.lean_max.neg(), self.g.lean_max);
            self.lean[1] = self.lean[1].add(ky.mul(self.dist[1].sub(self.lean[1]))).clamp(self.g.lean_max.neg(), self.g.lean_max);
        }
        let lean = if self.g.lean {
            let denom = self.g.lean_max.sub(self.g.lean_dead);
            let f = |v: T| -> T {
                if v == T::ZERO {
                    T::ZERO
                } else {
                    let mag = v.abs().sub(self.g.lean_dead).mul(self.g.lean_max).div(denom).clamp(T::ZERO, self.g.lean_max);
                    mag.mul(v.signum_zero())
                }
            };
            [f(self.lean[0]), f(self.lean[1])]
        } else {
            [T::ZERO, T::ZERO]
        };

        for k in 0..2 {
            self.cp_i[k] = self.cp_i[k].add(self.g.cp_ki.mul(com_eff[k].add(lean[k])).mul(dt)).clamp(self.g.cp_imax.neg(), self.g.cp_imax);
        }

        let dy = if n_grounded == 2 {
            inp.sole_pos[0][1].sub(inp.sole_pos[1][1]).abs()
        } else {
            T::ZERO
        };
        self.out.lean_xy = [if self.g.lean_lateral { lean[0] } else { T::ZERO }, lean[1]];
        let want_q = if self.g.lean_stagger != T::ZERO {
            lean[1].neg().div(h).mul(T::ONE.sub(dy.div(self.g.lean_stagger)).clamp(T::ZERO, T::ONE))
        } else {
            lean[1].neg().div(h)
        };
        let dq_lim = self.g.lean_slew.mul(dt);
        self.lean_q = self.lean_q.add(want_q.sub(self.lean_q).clamp(dq_lim.neg(), dq_lim));
        self.out.lean_q = self.lean_q;

        let p = [
            T::ONE.add(self.g.cp_gain_x).mul(cp[0]).add(self.cp_i[0]),
            T::ONE.add(self.g.cp_gain).mul(cp[1]).add(self.cp_i[1]),
        ];

        let (mut min_x, mut max_x, mut min_y, mut max_y) = (T::ZERO, T::ZERO, T::ZERO, T::ZERO);
        let mut first = true;
        for i in 0..2 {
            if inp.sole_on[i] {
                if first {
                    min_x = inp.sole_pos[i][0];
                    max_x = inp.sole_pos[i][0];
                    min_y = inp.sole_pos[i][1];
                    max_y = inp.sole_pos[i][1];
                    first = false;
                } else {
                    min_x = min_x.min(inp.sole_pos[i][0]);
                    max_x = max_x.max(inp.sole_pos[i][0]);
                    min_y = min_y.min(inp.sole_pos[i][1]);
                    max_y = max_y.max(inp.sole_pos[i][1]);
                }
            }
        }
        let lim_x = (
            min_x.sub(self.g.sole_half[0]).add(self.g.cop_limit_x).sub(ref_xy[0]),
            max_x.add(self.g.sole_half[0]).sub(self.g.cop_limit_x).sub(ref_xy[0]),
        );
        let lim_y = (
            min_y.sub(self.g.sole_half[1]).add(self.g.cop_margin_y).sub(ref_xy[1]),
            max_y.add(self.g.sole_half[1]).sub(self.g.cop_margin_y).sub(ref_xy[1]),
        );
        let p_y = p[1].clamp(lim_y.0, lim_y.1);
        let p_x = p[0].clamp(lim_x.0, lim_x.1);
        let single = n_grounded == 1 && !inp.stage_b_ds;
        self.out.cop_cmd = [ref_xy[0].add(p_x), ref_xy[1].add(p_y)];

        let mut ankle_y = T::ZERO;
        for i in 0..2 {
            if inp.sole_on[i] {
                ankle_y = ankle_y.add(inp.foot_pos_xy[i][1]);
            }
        }
        ankle_y = ankle_y.div(T::from_u32(n_grounded as u32));

        let tau_y = mass.mul(T::GRAVITY).mul(ankle_y.sub(ref_xy[1].add(p_y)));
        let seg = [
            inp.sole_pos[1][0].sub(inp.sole_pos[0][0]),
            inp.sole_pos[1][1].sub(inp.sole_pos[0][1]),
        ];
        let seg_dot = seg[0].mul(seg[0]).add(seg[1].mul(seg[1])).max(T::EPS6);
        let c_s0 = [inp.com[0].sub(inp.sole_pos[0][0]), inp.com[1].sub(inp.sole_pos[0][1])];
        let lam = c_s0[0].mul(seg[0]).add(c_s0[1].mul(seg[1])).div(seg_dot).clamp(T::ZERO, T::ONE);
        self.out.com_share = [T::ONE.sub(lam), lam];
        let share = [self.ank_w[0].mul(T::ONE.sub(lam)), self.ank_w[1].mul(lam)];
        let tot = share[0].add(share[1]);
        for i in 0..2 {
            let tau_i = if tot > T::ZERO { tau_y.mul(share[i]).div(tot) } else { T::ZERO };
            self.out.ankle_off[i] = Self::torque_to_angle(self.g.k_both_pitch, self.g.tau_lin_pitch, tau_i);
        }
        self.out.ankle_offset = Self::torque_to_angle(
            self.g.k_both_pitch,
            self.g.tau_lin_pitch,
            tau_y.div(T::from_u32(n_grounded as u32)),
        );
        if self.out.ankle_offset.sub(self.off_prev).abs() < T::QUIET_TOL {
            self.quiet_ticks = self.quiet_ticks.saturating_add(1);
            self.quiet = T::from_u32(self.quiet_ticks).mul(dt);
        } else {
            self.quiet_ticks = 0;
            self.quiet = T::ZERO;
        }
        let v = self.com_v[0].mul(self.com_v[0]).add(self.com_v[1].mul(self.com_v[1])).sqrt();
        if v > self.g.lock_release_v {
            self.still_ticks = 0;
            self.still = T::ZERO;
        } else if v < self.g.lock_still_v {
            self.still_ticks = self.still_ticks.saturating_add(1);
            self.still = T::from_u32(self.still_ticks).mul(dt);
        }
        if self.g.lock_release_d >= T::ZERO {
            let dn = self.dist[0].sub(self.dist_ref[0]).mul(self.dist[0].sub(self.dist_ref[0]))
                .add(self.dist[1].sub(self.dist_ref[1]).mul(self.dist[1].sub(self.dist_ref[1])))
                .sqrt();
            if self.still_ticks == 0 || dn > self.g.lock_release_d {
                self.still_ticks = 0;
                self.still = T::ZERO;
                self.dist_ref = self.dist;
            }
        }
        self.off_prev = self.out.ankle_offset;
        self.out.quiet = self.quiet;
        self.out.still = self.still;

        let clamped_p1 = p[1].abs().min(self.g.cop_hip).copysign(p[1]);
        let excess = p[1].sub(clamped_p1);
        self.hip_i = self.hip_i
            .add((self.g.hip_rate.neg().mul(excess).sub(self.g.hip_leak.mul(self.hip_i))).mul(dt))
            .clamp(self.g.hip_max.neg(), self.g.hip_max);
        let want_hip = self.g.hip_gain.neg().mul(excess).add(self.hip_i).clamp(self.g.hip_max.neg(), self.g.hip_max);
        let dh_lim = self.g.hip_slew.mul(dt);
        self.out.hip_lean = self.out.hip_lean.add(want_hip.sub(self.out.hip_lean).clamp(dh_lim.neg(), dh_lim));

        for i in 0..2 {
            if single && inp.sole_on[i] && self.g.ss_ankle_torque {
                let dx = ref_xy[0].add(p[0]).sub(inp.foot_pos_xy[i][0]).clamp(self.g.cop_limit_x.neg(), self.g.cop_limit_x);
                self.out.ankle_roll_valid[i] = true;
                self.out.ankle_roll[i] = Self::torque_to_angle(
                    self.g.k_both_roll,
                    self.g.tau_lin_roll,
                    mass.mul(T::GRAVITY).mul(dx),
                );
            } else {
                self.out.ankle_roll_valid[i] = false;
                self.out.ankle_roll[i] = T::ZERO;
            }
        }

        if single {
            if !self.single_prev {
                self.shift_hold = self.out.hip_shift;
                self.ss_i = T::ZERO;
                self.swing_free = false;
                self.swing_roll_f_init = false;
            }
            let ex = self.com_f[0].add(if self.g.lean_lateral { lean[0] } else { T::ZERO });
            let vx = self.com_v[0];
            self.ss_i = self.ss_i.add(self.g.ss_ki.mul(ex).mul(dt)).clamp(self.g.roll_max.neg(), self.g.roll_max);
            self.out.hip_shift = self.shift_hold
                .sub(self.g.ss_kp.mul(ex.add(vx.div(omega))))
                .sub(self.ss_i)
                .clamp(self.g.roll_max.neg(), self.g.roll_max);
            let ss_lim = self.g.ss_slew.mul(dt);
            let rs_lim = self.g.roll_slew.mul(dt);
            for i in 0..2 {
                let cur = self.out.hip_roll_cmd[i];
                if inp.sole_on[i] {
                    self.out.hip_roll_cmd[i] = cur.add(self.out.hip_shift.sub(cur).clamp(ss_lim.neg(), ss_lim));
                } else {
                    if load_ok[i] && inp.loads[i] < self.g.ground_load.mul(mass).mul(T::GRAVITY) {
                        self.swing_free = true;
                    }
                    let want = if inp.swing_land || inp.swing_parallel {
                        let b = if inp.swing_ik {
                            dt.div(self.g.swing_roll_tau.add(dt))
                        } else {
                            T::ONE
                        };
                        if !self.swing_roll_f_init {
                            self.swing_roll_f = cur;
                            self.swing_roll_f_init = true;
                        }
                        self.swing_roll_f = self.swing_roll_f.add(b.mul(self.out.hip_shift.sub(self.swing_roll_f)));
                        self.swing_roll_f
                    } else if self.swing_free {
                        self.g.swing_clear
                    } else {
                        self.shift_hold
                    };
                    self.out.hip_roll_cmd[i] = cur.add(want.sub(cur).clamp(rs_lim.neg(), rs_lim));
                }
            }
        } else {
            let mut ff = if self.g.lat_ff {
                let mid_x = T::HALF.mul(inp.sole_pos[0][0].add(inp.sole_pos[1][0]));
                ref_xy[0].sub(mid_x).div(self.g.leg)
            } else {
                T::ZERO
            };
            let lx = if self.g.lean_lateral { lean[0] } else { T::ZERO };
            ff = ff.sub(lx.div(self.g.leg));
            if self.single_prev {
                self.roll_i = ff.sub(self.out.hip_shift).sub(self.g.roll_kp.mul(self.com_f[0].add(lx)));
            }
            self.roll_i = self.roll_i
                .add(self.g.roll_ki.mul(self.com_f[0].add(lx)).mul(dt))
                .clamp(self.g.roll_max.neg(), self.g.roll_max);
            let want = ff
                .sub(
                    self.g.roll_kp.mul(self.com_f[0].add(lx))
                        .add(self.g.roll_kd.mul(self.com_v[0]))
                        .add(self.roll_i),
                )
                .clamp(self.g.roll_max.neg(), self.g.roll_max);
            let rs_lim = self.g.roll_slew.mul(dt);
            let ss_lim = self.g.ss_slew.mul(dt);
            self.out.hip_shift = self.out.hip_shift.add(want.sub(self.out.hip_shift).clamp(rs_lim.neg(), rs_lim));
            for i in 0..2 {
                let cur = self.out.hip_roll_cmd[i];
                self.out.hip_roll_cmd[i] = cur.add(self.out.hip_shift.sub(cur).clamp(ss_lim.neg(), ss_lim));
            }
        }
        self.single_prev = single;
        self.out
    }
}

#[cfg(feature = "ffi")]
pub mod ffi;

#[cfg(all(feature = "ffi", not(test)))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_inp<T: Scalar>(tick: u32) -> Inputs<T> {
        let f = T::from_f64;
        Inputs {
            dt: f(0.001),
            tick,
            mass: f(20.0),
            balance_enabled: true,
            still_gate: true,
            stage_b_ds: false,
            swing: -1,
            swing_land: false,
            swing_parallel: false,
            swing_ik: true,
            com: [f(0.0), f(0.0), f(0.9)],
            e: [f(0.0), f(0.0)],
            sole_pos: [[f(-0.08), f(0.0), f(0.0)], [f(0.08), f(0.0), f(0.0)]],
            sole_on: [true, true],
            foot_pos_xy: [[f(-0.08), f(0.0)], [f(0.08), f(0.0)]],
            loads: [f(100.0), f(100.0)],
            cop_meas: [f(0.0), f(0.0)],
            cop_valid: true,
            head_gyro_xy: [f(0.0), f(0.0)],
            roll_i_delta: f(0.0),
        }
    }

    #[test]
    fn nan_and_missing_sensor_safe() {
        let g64 = Gains::<f64>::defaults(100.0, 2.0, 100.0, 2.0, 0.8);
        let mut bl = BalanceLoop::new(g64, 20.0, -0.05);
        let mut bad = base_inp::<f64>(1000);
        bad.com[0] = f64::NAN;
        let out = bl.step(&bad);
        assert!(out.fault);
        assert_eq!(out.fault_age_ticks, 1);
        assert_eq!(out.ankle_off, [-0.05, -0.05]);
        let out_b = bl.step(&bad);
        assert_eq!(out_b.fault_age_ticks, 2);

        let mut missing_cop = base_inp::<f64>(1002);
        missing_cop.cop_meas = [f64::NAN, f64::NAN];
        missing_cop.cop_valid = false;
        let out2 = bl.step(&missing_cop);
        assert!(!out2.fault);
        assert_eq!(out2.fault_age_ticks, 0);
        assert!(out2.ankle_off[0].is_finite());
        assert!(out2.hip_lean.is_finite());
    }

    #[test]
    fn nan_load_does_not_set_swing_free() {
        let g32 = Gains::<f32>::defaults(100.0, 2.0, 100.0, 2.0, 0.8);
        let mut bl = BalanceLoop::new(g32, 20.0, -0.05);
        for t in 0..600u32 {
            bl.step(&base_inp::<f32>(t));
        }
        // Single support on L, R lifting with NaN load -> must NOT set swing_free
        let mut lift_nan = base_inp::<f32>(600);
        lift_nan.sole_on = [true, false];
        lift_nan.loads = [200.0, f32::NAN];
        let o_nan = bl.step(&lift_nan);
        assert!(o_nan.load_fault[1]);
        assert!(!bl.swing_free);
        assert_eq!(o_nan.hip_roll_cmd[1], 0.0);

        // Next tick with 0 N load DOES set swing_free
        let mut lift_zero = lift_nan;
        lift_zero.tick = 601;
        lift_zero.loads = [200.0, 0.0];
        let o_zero = bl.step(&lift_zero);
        assert!(!o_zero.load_fault[1]);
        assert!(bl.swing_free);
    }

    #[test]
    fn sensor_gap_and_missed_ticks_no_ankle_kick() {
        let g32 = Gains::<f32>::defaults(100.0, 2.0, 100.0, 2.0, 0.8);
        for gap_ms in [1u32, 5, 20, 100] {
            let mut bl_ref = BalanceLoop::new(g32, 20.0, -0.05);
            let mut bl_nan = BalanceLoop::new(g32, 20.0, -0.05);
            let mut bl_miss = BalanceLoop::new(g32, 20.0, -0.05);
            for t in 0..600u32 {
                let mut inp = base_inp::<f32>(t);
                inp.com = [0.0, 0.05 * (t as f32) * 0.001, 0.9];
                inp.e = [0.0, 0.05 * (t as f32) * 0.001];
                bl_ref.step(&inp);
                bl_nan.step(&inp);
                bl_miss.step(&inp);
            }
            for dt_i in 0..gap_ms {
                let t = 600 + dt_i;
                let mut good = base_inp::<f32>(t);
                good.com = [0.0, 0.05 * (t as f32) * 0.001, 0.9];
                good.e = [0.0, 0.05 * (t as f32) * 0.001];
                bl_ref.step(&good);

                let mut bad = good;
                bad.com[1] = f32::NAN;
                let o = bl_nan.step(&bad);
                assert!(o.fault);
                assert_eq!(o.fault_age_ticks, dt_i + 1);
            }
            let t_rec = 600 + gap_ms;
            let mut rec = base_inp::<f32>(t_rec);
            rec.com = [0.0, 0.05 * (t_rec as f32) * 0.001, 0.9];
            rec.e = [0.0, 0.05 * (t_rec as f32) * 0.001];
            let o_ref = bl_ref.step(&rec);
            let o_nan = bl_nan.step(&rec);
            let o_miss = bl_miss.step(&rec);
            assert!(!o_nan.fault);
            let (cop_tol, ank_tol) = match gap_ms {
                1 => (0.0008, 0.0015),
                5 => (0.0035, 0.0070),
                20 => (0.0120, 0.0230),
                _ => (0.0400, 0.0780),
            };
            assert!(o_nan.cop_cmd[1].abs() < 0.095 && o_miss.cop_cmd[1].abs() < 0.095);
            assert!((o_nan.cop_cmd[1] - o_ref.cop_cmd[1]).abs() < cop_tol, "gap={gap_ms}ms: {} vs ref {}", o_nan.cop_cmd[1], o_ref.cop_cmd[1]);
            assert!((o_miss.cop_cmd[1] - o_ref.cop_cmd[1]).abs() < cop_tol, "miss={gap_ms}ms: {} vs ref {}", o_miss.cop_cmd[1], o_ref.cop_cmd[1]);
            assert!((o_nan.ankle_off[0] - o_ref.ankle_off[0]).abs() < ank_tol, "gap={gap_ms}ms ankle: {} vs ref {}", o_nan.ankle_off[0], o_ref.ankle_off[0]);
            assert!((o_miss.ankle_off[0] - o_ref.ankle_off[0]).abs() < ank_tol, "miss={gap_ms}ms ankle: {} vs ref {}", o_miss.ankle_off[0], o_ref.ankle_off[0]);
        }
    }

    #[test]
    fn roll_i_delta_applied_on_faulted_tick() {
        let g32 = Gains::<f32>::defaults(100.0, 2.0, 100.0, 2.0, 0.8);
        let mut bl_good = BalanceLoop::new(g32, 20.0, -0.05);
        let mut bl_fault = BalanceLoop::new(g32, 20.0, -0.05);
        for t in 0..600u32 {
            let inp = base_inp::<f32>(t);
            bl_good.step(&inp);
            bl_fault.step(&inp);
        }

        let mut i0 = base_inp::<f32>(600);
        i0.roll_i_delta = 0.05;
        bl_good.step(&i0);

        let mut i0_bad = i0;
        i0_bad.com[0] = f32::NAN;
        let o_bad = bl_fault.step(&i0_bad);
        assert!(o_bad.fault);

        // Next good tick: bl_fault must retain the 0.05 roll_i shift once only.
        assert!((bl_fault.roll_i - 0.05).abs() < 1e-6);
        let i1 = base_inp::<f32>(601);
        let mut o_good = bl_good.step(&i1);
        let mut o_rec = bl_fault.step(&i1);
        assert!(!o_rec.fault);
        assert!((bl_fault.roll_i - bl_good.roll_i).abs() < 1e-6);
        for t in 602..1100u32 {
            let inp = base_inp::<f32>(t);
            o_good = bl_good.step(&inp);
            o_rec = bl_fault.step(&inp);
        }
        assert!((o_rec.hip_roll_cmd[0] - o_good.hip_roll_cmd[0]).abs() < 1e-6, "rec {:?} vs good {:?}", o_rec.hip_roll_cmd, o_good.hip_roll_cmd);
        assert!(o_rec.hip_roll_cmd[0].abs() > 0.04, "expected ~0.05 shift, got {:?}", o_rec.hip_roll_cmd);

        // Non-finite roll_i_delta still faults without corrupting roll_i.
        let mut i2_nan = base_inp::<f32>(1100);
        i2_nan.roll_i_delta = f32::NAN;
        assert!(bl_fault.step(&i2_nan).fault);
        let o3 = bl_fault.step(&base_inp::<f32>(1101));
        assert!(!o3.fault);
        assert!((bl_fault.roll_i - 0.05).abs() < 1e-6);
        assert!((o3.hip_roll_cmd[0] - o_good.hip_roll_cmd[0]).abs() < 1e-6);
    }

    #[test]
    fn u32_tick_5h_and_wrap_match_t0() {
        let g32 = Gains::<f32>::defaults(100.0, 2.0, 100.0, 2.0, 0.8);
        let mk = |tick: u32, idx: usize| {
            let mut inp = base_inp::<f32>(tick);
            inp.com = [0.002 * ((idx as f32) * 0.01), -0.005, 0.9];
            inp.e = [0.002, -0.005];
            inp.cop_meas = [0.001, -0.004];
            inp
        };
        let mut bl0 = BalanceLoop::new(g32, 20.0, -0.05);
        let mut bl5h = BalanceLoop::new(g32, 20.0, -0.05);
        let mut bl_wrap = BalanceLoop::new(g32, 20.0, -0.05);
        let five_h: u32 = 5 * 3600 * 1000;
        let near_wrap: u32 = u32::MAX - 100;
        for i in 0..700u32 {
            let o0 = bl0.step(&mk(i, i as usize));
            let o5 = bl5h.step(&mk(five_h.wrapping_add(i), i as usize));
            let ow = bl_wrap.step(&mk(near_wrap.wrapping_add(i), i as usize));
            assert_eq!(o0.ankle_off, o5.ankle_off);
            assert_eq!(o0.ankle_off, ow.ankle_off);
            assert_eq!(o0.cop_cmd, o5.cop_cmd);
            assert_eq!(o0.cop_cmd, ow.cop_cmd);
            assert_eq!(o0.still, o5.still);
            assert_eq!(o0.still, ow.still);
        }
    }

    #[test]
    fn state_size_reported() {
        let sz32 = core::mem::size_of::<BalanceLoop<f32>>();
        let sz64 = core::mem::size_of::<BalanceLoop<f64>>();
        assert!(sz32 > 0 && sz32 < 1024);
        assert!(sz64 > sz32);
    }
}
