use crate::{BalanceLoop, Gains, Inputs, Outputs, Scalar};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CGains {
    pub cp_gain: f64,
    pub cp_gain_x: f64,
    pub cp_ki: f64,
    pub cp_imax: f64,
    pub bal_tau: f64,
    pub dob_tau: f64,
    pub dob_tau_ss: f64,
    pub dob_max: f64,
    pub cop_margin_y: f64,
    pub cop_limit_x: f64,
    pub cop_hip: f64,
    pub hip_gain: f64,
    pub hip_rate: f64,
    pub hip_leak: f64,
    pub hip_max: f64,
    pub hip_slew: f64,
    pub ankle_quiet: f64,
    pub ankle_blend: f64,
    pub lock_release_v: f64,
    pub lock_still_v: f64,
    pub lock_release_d: f64,
    pub roll_kp: f64,
    pub roll_ki: f64,
    pub roll_kd: f64,
    pub roll_max: f64,
    pub roll_slew: f64,
    pub ss_kp: f64,
    pub ss_ki: f64,
    pub ss_slew: f64,
    pub swing_clear: f64,
    pub swing_roll_tau: f64,
    pub ss_ankle_torque: u8,
    pub bal_start_ms: u32,
    pub sole_half: [f64; 2],
    pub ground_load: f64,
    pub lat_ff: u8,
    pub lean: u8,
    pub lean_tau: f64,
    pub lean_tau_x: f64,
    pub lean_max: f64,
    pub lean_dead: f64,
    pub lean_stagger: f64,
    pub lean_slew: f64,
    pub lean_lateral: u8,
    pub head_imu_gain: f64,
    pub com_deadband: f64,
    pub k_both_pitch: f64,
    pub tau_lin_pitch: f64,
    pub k_both_roll: f64,
    pub tau_lin_roll: f64,
    pub leg: f64,
}

fn to_gains<T: Scalar>(c: &CGains) -> Gains<T> {
    let f = T::from_f64;
    Gains {
        cp_gain: f(c.cp_gain),
        cp_gain_x: f(c.cp_gain_x),
        cp_ki: f(c.cp_ki),
        cp_imax: f(c.cp_imax),
        bal_tau: f(c.bal_tau),
        dob_tau: f(c.dob_tau),
        dob_tau_ss: f(c.dob_tau_ss),
        dob_max: f(c.dob_max),
        cop_margin_y: f(c.cop_margin_y),
        cop_limit_x: f(c.cop_limit_x),
        cop_hip: f(c.cop_hip),
        hip_gain: f(c.hip_gain),
        hip_rate: f(c.hip_rate),
        hip_leak: f(c.hip_leak),
        hip_max: f(c.hip_max),
        hip_slew: f(c.hip_slew),
        ankle_quiet: f(c.ankle_quiet),
        ankle_blend: f(c.ankle_blend),
        lock_release_v: f(c.lock_release_v),
        lock_still_v: f(c.lock_still_v),
        lock_release_d: f(c.lock_release_d),
        roll_kp: f(c.roll_kp),
        roll_ki: f(c.roll_ki),
        roll_kd: f(c.roll_kd),
        roll_max: f(c.roll_max),
        roll_slew: f(c.roll_slew),
        ss_kp: f(c.ss_kp),
        ss_ki: f(c.ss_ki),
        ss_slew: f(c.ss_slew),
        swing_clear: f(c.swing_clear),
        swing_roll_tau: f(c.swing_roll_tau),
        ss_ankle_torque: c.ss_ankle_torque != 0,
        bal_start_ms: c.bal_start_ms,
        sole_half: [f(c.sole_half[0]), f(c.sole_half[1])],
        ground_load: f(c.ground_load),
        lat_ff: c.lat_ff != 0,
        lean: c.lean != 0,
        lean_tau: f(c.lean_tau),
        lean_tau_x: f(c.lean_tau_x),
        lean_max: f(c.lean_max),
        lean_dead: f(c.lean_dead),
        lean_stagger: f(c.lean_stagger),
        lean_slew: f(c.lean_slew),
        lean_lateral: c.lean_lateral != 0,
        head_imu_gain: f(c.head_imu_gain),
        com_deadband: f(c.com_deadband),
        k_both_pitch: f(c.k_both_pitch),
        tau_lin_pitch: f(c.tau_lin_pitch),
        k_both_roll: f(c.k_both_roll),
        tau_lin_roll: f(c.tau_lin_roll),
        leg: f(c.leg),
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CInputs {
    pub dt: f64,
    pub tick: u32,
    pub mass: f64,
    pub balance_enabled: u8,
    pub still_gate: u8,
    pub stage_b_ds: u8,
    pub swing: i8,
    pub swing_land: u8,
    pub swing_parallel: u8,
    pub swing_ik: u8,
    pub sole_on: [u8; 2],
    pub cop_valid: u8,
    pub com: [f64; 3],
    pub e: [f64; 2],
    pub sole_pos: [[f64; 3]; 2],
    pub foot_pos_xy: [[f64; 2]; 2],
    pub loads: [f64; 2],
    pub cop_meas: [f64; 2],
    pub head_gyro_xy: [f64; 2],
    pub roll_i_delta: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct COutputs {
    pub ankle_off: [f64; 2],
    pub ankle_offset: f64,
    pub ankle_roll: [f64; 2],
    pub hip_lean: f64,
    pub hip_shift: f64,
    pub hip_roll_cmd: [f64; 2],
    pub lean_xy: [f64; 2],
    pub lean_q: f64,
    pub com_share: [f64; 2],
    pub cop_cmd: [f64; 2],
    pub com_f: [f64; 2],
    pub com_v: [f64; 2],
    pub still: f64,
    pub quiet: f64,
    pub fault_age_ticks: u32,
    pub ankle_roll_valid: [u8; 2],
    pub load_fault: [u8; 2],
    pub fault: u8,
}

fn to_inputs<T: Scalar>(c: &CInputs) -> Inputs<T> {
    let f = T::from_f64;
    Inputs {
        dt: f(c.dt),
        tick: c.tick,
        mass: f(c.mass),
        balance_enabled: c.balance_enabled != 0,
        still_gate: c.still_gate != 0,
        stage_b_ds: c.stage_b_ds != 0,
        swing: c.swing,
        swing_land: c.swing_land != 0,
        swing_parallel: c.swing_parallel != 0,
        swing_ik: c.swing_ik != 0,
        com: [f(c.com[0]), f(c.com[1]), f(c.com[2])],
        e: [f(c.e[0]), f(c.e[1])],
        sole_pos: [
            [f(c.sole_pos[0][0]), f(c.sole_pos[0][1]), f(c.sole_pos[0][2])],
            [f(c.sole_pos[1][0]), f(c.sole_pos[1][1]), f(c.sole_pos[1][2])],
        ],
        sole_on: [c.sole_on[0] != 0, c.sole_on[1] != 0],
        foot_pos_xy: [
            [f(c.foot_pos_xy[0][0]), f(c.foot_pos_xy[0][1])],
            [f(c.foot_pos_xy[1][0]), f(c.foot_pos_xy[1][1])],
        ],
        loads: [f(c.loads[0]), f(c.loads[1])],
        cop_meas: [f(c.cop_meas[0]), f(c.cop_meas[1])],
        cop_valid: c.cop_valid != 0,
        head_gyro_xy: [f(c.head_gyro_xy[0]), f(c.head_gyro_xy[1])],
        roll_i_delta: f(c.roll_i_delta),
    }
}

fn from_outputs<T: Scalar>(o: Outputs<T>) -> COutputs {
    COutputs {
        ankle_off: [o.ankle_off[0].to_f64(), o.ankle_off[1].to_f64()],
        ankle_offset: o.ankle_offset.to_f64(),
        ankle_roll: [o.ankle_roll[0].to_f64(), o.ankle_roll[1].to_f64()],
        hip_lean: o.hip_lean.to_f64(),
        hip_shift: o.hip_shift.to_f64(),
        hip_roll_cmd: [o.hip_roll_cmd[0].to_f64(), o.hip_roll_cmd[1].to_f64()],
        lean_xy: [o.lean_xy[0].to_f64(), o.lean_xy[1].to_f64()],
        lean_q: o.lean_q.to_f64(),
        com_share: [o.com_share[0].to_f64(), o.com_share[1].to_f64()],
        cop_cmd: [o.cop_cmd[0].to_f64(), o.cop_cmd[1].to_f64()],
        com_f: [o.com_f[0].to_f64(), o.com_f[1].to_f64()],
        com_v: [o.com_v[0].to_f64(), o.com_v[1].to_f64()],
        still: o.still.to_f64(),
        quiet: o.quiet.to_f64(),
        fault_age_ticks: o.fault_age_ticks,
        ankle_roll_valid: [o.ankle_roll_valid[0] as u8, o.ankle_roll_valid[1] as u8],
        load_fault: [o.load_fault[0] as u8, o.load_fault[1] as u8],
        fault: o.fault as u8,
    }
}

#[no_mangle]
pub extern "C" fn bl_size_f64() -> usize {
    core::mem::size_of::<BalanceLoop<f64>>()
}

#[no_mangle]
pub extern "C" fn bl_size_f32() -> usize {
    core::mem::size_of::<BalanceLoop<f32>>()
}

#[no_mangle]
pub unsafe extern "C" fn bl_init_f64(
    ptr: *mut BalanceLoop<f64>,
    gains: *const CGains,
    mass: f64,
    pre_ankle_offset: f64,
) {
    ptr.write(BalanceLoop::new(to_gains::<f64>(&*gains), mass, pre_ankle_offset));
}

#[no_mangle]
pub unsafe extern "C" fn bl_init_f32(
    ptr: *mut BalanceLoop<f32>,
    gains: *const CGains,
    mass: f64,
    pre_ankle_offset: f64,
) {
    ptr.write(BalanceLoop::new(to_gains::<f32>(&*gains), mass as f32, pre_ankle_offset as f32));
}

#[no_mangle]
pub unsafe extern "C" fn bl_step_f64(
    ptr: *mut BalanceLoop<f64>,
    inp: *const CInputs,
    out: *mut COutputs,
) {
    let o = (*ptr).step(&to_inputs::<f64>(&*inp));
    *out = from_outputs(o);
}

#[no_mangle]
pub unsafe extern "C" fn bl_step_f32(
    ptr: *mut BalanceLoop<f32>,
    inp: *const CInputs,
    out: *mut COutputs,
) {
    let o = (*ptr).step(&to_inputs::<f32>(&*inp));
    *out = from_outputs(o);
}
