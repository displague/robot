use crate::{BalanceLoop, Gains, Inputs, Outputs, Scalar};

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
    pub still: f64,
    pub quiet: f64,
    pub ankle_roll_valid: [u8; 2],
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
        still: o.still.to_f64(),
        quiet: o.quiet.to_f64(),
        ankle_roll_valid: [o.ankle_roll_valid[0] as u8, o.ankle_roll_valid[1] as u8],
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
    k_both_pitch: f64,
    tau_lin_pitch: f64,
    k_both_roll: f64,
    tau_lin_roll: f64,
    leg: f64,
    mass: f64,
    pre_ankle_offset: f64,
    cp_gain: f64,
) {
    let mut g = Gains::<f64>::defaults(k_both_pitch, tau_lin_pitch, k_both_roll, tau_lin_roll, leg);
    g.cp_gain = cp_gain;
    ptr.write(BalanceLoop::new(g, mass, pre_ankle_offset));
}

#[no_mangle]
pub unsafe extern "C" fn bl_init_f32(
    ptr: *mut BalanceLoop<f32>,
    k_both_pitch: f64,
    tau_lin_pitch: f64,
    k_both_roll: f64,
    tau_lin_roll: f64,
    leg: f64,
    mass: f64,
    pre_ankle_offset: f64,
    cp_gain: f64,
) {
    let mut g = Gains::<f32>::defaults(
        k_both_pitch as f32,
        tau_lin_pitch as f32,
        k_both_roll as f32,
        tau_lin_roll as f32,
        leg as f32,
    );
    g.cp_gain = cp_gain as f32;
    ptr.write(BalanceLoop::new(g, mass as f32, pre_ankle_offset as f32));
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
