use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_double, c_int};
use std::path::Path;

pub const OBJ_BODY: c_int = 1;
pub const OBJ_JOINT: c_int = 2;
pub const OBJ_GEOM: c_int = 3;
pub const OBJ_ACTUATOR: c_int = 4;
pub const OBJ_TENDON: c_int = 5;
pub const OBJ_EQUALITY: c_int = 6;
pub const OBJ_SENSOR: c_int = 7;
pub const CNSTR_EQUALITY: c_int = 0;

#[repr(C)]
pub struct MjModel {
    _private: [u8; 0],
}

#[repr(C)]
pub struct MjData {
    _private: [u8; 0],
}

extern "C" {
    fn shim_load_xml(path: *const c_char, err: *mut c_char, err_sz: c_int) -> *mut MjModel;
    fn shim_load_xml_string(xml: *const c_char, len: c_int, err: *mut c_char, err_sz: c_int) -> *mut MjModel;
    fn shim_make_data(m: *const MjModel) -> *mut MjData;
    fn shim_delete_data(d: *mut MjData);
    fn shim_delete_model(m: *mut MjModel);
    fn shim_reset_data(m: *const MjModel, d: *mut MjData);
    fn shim_forward(m: *const MjModel, d: *mut MjData);
    fn shim_step(m: *const MjModel, d: *mut MjData);
    fn shim_kinematics(m: *const MjModel, d: *mut MjData);
    fn shim_body_id(m: *const MjModel, name: *const c_char) -> c_int;
    fn shim_joint_id(m: *const MjModel, name: *const c_char) -> c_int;
    fn shim_geom_id(m: *const MjModel, name: *const c_char) -> c_int;
    fn shim_actuator_id(m: *const MjModel, name: *const c_char) -> c_int;
    fn shim_tendon_id(m: *const MjModel, name: *const c_char) -> c_int;
    fn shim_equality_id(m: *const MjModel, name: *const c_char) -> c_int;
    fn shim_sensor_id(m: *const MjModel, name: *const c_char) -> c_int;
    fn shim_cnstr_equality() -> c_int;
    fn shim_body_name(m: *const MjModel, id: c_int) -> *const c_char;
    fn shim_contact_force(m: *const MjModel, d: *const MjData, id: c_int, f6: *mut c_double);

    fn shim_opt_timestep(m: *const MjModel) -> c_double;
    fn shim_set_noslip(m: *mut MjModel, iters: c_int);
    fn shim_set_floor_mu(m: *mut MjModel, mu: c_double);

    fn shim_nbody(m: *const MjModel) -> c_int;
    fn shim_nq(m: *const MjModel) -> c_int;
    fn shim_nv(m: *const MjModel) -> c_int;
    fn shim_nu(m: *const MjModel) -> c_int;
    fn shim_ntendon(m: *const MjModel) -> c_int;
    fn shim_ncon(d: *const MjData) -> c_int;
    fn shim_nefc(d: *const MjData) -> c_int;
    fn shim_time(d: *const MjData) -> c_double;

    fn shim_jnt_qposadr(m: *const MjModel) -> *const c_int;
    fn shim_jnt_dofadr(m: *const MjModel) -> *const c_int;
    fn shim_jnt_range(m: *const MjModel) -> *const c_double;
    fn shim_tendon_lengthspring(m: *const MjModel) -> *const c_double;
    fn shim_tendon_stiffness(m: *const MjModel) -> *const c_double;
    fn shim_body_mass(m: *const MjModel) -> *const c_double;
    fn shim_body_rootid(m: *const MjModel) -> *const c_int;
    fn shim_body_jntadr(m: *const MjModel) -> *const c_int;
    fn shim_body_mocapid(m: *const MjModel) -> *const c_int;
    fn shim_geom_bodyid(m: *const MjModel) -> *const c_int;
    fn shim_geom_contype(m: *const MjModel) -> *const c_int;
    fn shim_set_eq_data0(m: *mut MjModel, eq_id: c_int, val: c_double);
    fn shim_dof_frictionloss(m: *mut MjModel) -> *mut c_double;

    fn shim_qpos(d: *mut MjData) -> *mut c_double;
    fn shim_qvel(d: *mut MjData) -> *mut c_double;
    fn shim_ctrl(d: *mut MjData) -> *mut c_double;
    fn shim_xpos(d: *mut MjData) -> *mut c_double;
    fn shim_xmat(d: *mut MjData) -> *mut c_double;
    fn shim_xanchor(d: *mut MjData) -> *mut c_double;
    fn shim_subtree_com(d: *mut MjData) -> *mut c_double;
    fn shim_ten_length(d: *const MjData) -> *const c_double;
    fn shim_actuator_force(d: *const MjData) -> *const c_double;
    fn shim_xfrc_applied(d: *mut MjData) -> *mut c_double;
    fn shim_xquat(d: *const MjData) -> *const c_double;
    fn shim_sensordata(d: *const MjData) -> *const c_double;
    fn shim_sensor_adr(m: *const MjModel) -> *const c_int;
    fn shim_sensor_dim(m: *const MjModel) -> *const c_int;
    fn shim_nsensordata(m: *const MjModel) -> c_int;
    fn shim_get_eq_active(d: *const MjData, id: c_int) -> c_int;
    fn shim_set_eq_active(d: *mut MjData, id: c_int, on: c_int);
    fn shim_efc_type(d: *const MjData) -> *const c_int;
    fn shim_efc_id(d: *const MjData) -> *const c_int;
    fn shim_efc_force(d: *const MjData) -> *const c_double;
    fn shim_contact_info(d: *const MjData, idx: c_int, g1: *mut c_int, g2: *mut c_int, pos3: *mut c_double);
}

pub struct ModelData {
    pub m: *mut MjModel,
    pub d: *mut MjData,
}

unsafe impl Send for ModelData {}

impl ModelData {
    pub fn load_xml(path: &Path) -> Result<Self, String> {
        let cpath = CString::new(path.to_str().ok_or("invalid path")?).map_err(|e| e.to_string())?;
        let mut err = [0 as c_char; 1024];
        let m = unsafe { shim_load_xml(cpath.as_ptr(), err.as_mut_ptr(), err.len() as c_int) };
        Self::finish_load(m, &err)
    }

    pub fn load_xml_string(xml: &str) -> Result<Self, String> {
        let mut err = [0 as c_char; 1024];
        let m = unsafe {
            shim_load_xml_string(xml.as_ptr() as *const c_char, xml.len() as c_int, err.as_mut_ptr(), err.len() as c_int)
        };
        Self::finish_load(m, &err)
    }

    fn finish_load(m: *mut MjModel, err: &[c_char; 1024]) -> Result<Self, String> {
        if m.is_null() {
            let msg = unsafe { CStr::from_ptr(err.as_ptr()) }.to_string_lossy().into_owned();
            return Err(format!("mj_loadXML failed: {msg}"));
        }
        let d = unsafe { shim_make_data(m) };
        if d.is_null() {
            unsafe { shim_delete_model(m) };
            return Err("mj_makeData returned null".into());
        }
        Ok(Self { m, d })
    }

    pub fn make_scratch_data(&self) -> *mut MjData {
        unsafe { shim_make_data(self.m) }
    }

    pub fn delete_scratch_data(&self, d: *mut MjData) {
        unsafe { shim_delete_data(d) }
    }

    pub fn reset(&mut self) {
        unsafe {
            shim_reset_data(self.m, self.d);
            shim_forward(self.m, self.d);
        }
    }

    pub fn forward(&mut self) {
        unsafe { shim_forward(self.m, self.d) }
    }

    pub fn step(&mut self) {
        unsafe { shim_step(self.m, self.d) }
    }

    pub fn kinematics(&self, d: *mut MjData) {
        unsafe { shim_kinematics(self.m, d) }
    }

    pub fn set_noslip(&mut self, iters: i32) {
        unsafe { shim_set_noslip(self.m, iters) }
    }

    pub fn set_floor_mu(&mut self, mu: f64) {
        unsafe { shim_set_floor_mu(self.m, mu) }
    }

    pub fn timestep(&self) -> f64 {
        unsafe { shim_opt_timestep(self.m) }
    }

    pub fn time(&self) -> f64 {
        unsafe { shim_time(self.d) }
    }

    pub fn nbody(&self) -> usize { unsafe { shim_nbody(self.m) as usize } }
    pub fn nq(&self) -> usize { unsafe { shim_nq(self.m) as usize } }
    pub fn nv(&self) -> usize { unsafe { shim_nv(self.m) as usize } }
    pub fn nu(&self) -> usize { unsafe { shim_nu(self.m) as usize } }
    pub fn ntendon(&self) -> usize { unsafe { shim_ntendon(self.m) as usize } }
    pub fn ncon(&self) -> usize { unsafe { shim_ncon(self.d) as usize } }
    pub fn nefc(&self) -> usize { unsafe { shim_nefc(self.d) as usize } }

    pub fn name2id(&self, typ: c_int, name: &str) -> i32 {
        let cname = CString::new(name).unwrap();
        unsafe {
            match typ {
                OBJ_BODY => shim_body_id(self.m, cname.as_ptr()),
                OBJ_JOINT => shim_joint_id(self.m, cname.as_ptr()),
                OBJ_GEOM => shim_geom_id(self.m, cname.as_ptr()),
                OBJ_ACTUATOR => shim_actuator_id(self.m, cname.as_ptr()),
                OBJ_TENDON => shim_tendon_id(self.m, cname.as_ptr()),
                OBJ_EQUALITY => shim_equality_id(self.m, cname.as_ptr()),
                OBJ_SENSOR => shim_sensor_id(self.m, cname.as_ptr()),
                _ => -1,
            }
        }
    }

    pub fn cnstr_equality(&self) -> c_int {
        unsafe { shim_cnstr_equality() }
    }

    pub fn id2name(&self, _typ: c_int, id: i32) -> &str {
        unsafe {
            let p = shim_body_name(self.m, id);
            if p.is_null() { "" } else { CStr::from_ptr(p).to_str().unwrap_or("") }
        }
    }

    pub fn jnt_qposadr(&self, j: i32) -> usize { unsafe { *shim_jnt_qposadr(self.m).offset(j as isize) as usize } }
    pub fn jnt_dofadr(&self, j: i32) -> usize { unsafe { *shim_jnt_dofadr(self.m).offset(j as isize) as usize } }
    pub fn jnt_range(&self, j: i32) -> [f64; 2] {
        unsafe {
            let p = shim_jnt_range(self.m).offset((2 * j) as isize);
            [*p, *p.offset(1)]
        }
    }

    pub fn tendon_lengthspring(&self, t: i32) -> [f64; 2] {
        unsafe {
            let p = shim_tendon_lengthspring(self.m).offset((2 * t) as isize);
            [*p, *p.offset(1)]
        }
    }

    pub fn tendon_stiffness(&self, t: i32) -> f64 {
        unsafe { *shim_tendon_stiffness(self.m).offset(t as isize) }
    }

    pub fn body_mass(&self, b: i32) -> f64 { unsafe { *shim_body_mass(self.m).offset(b as isize) } }
    pub fn body_rootid(&self, b: i32) -> i32 { unsafe { *shim_body_rootid(self.m).offset(b as isize) } }
    pub fn body_jntadr(&self, b: i32) -> i32 { unsafe { *shim_body_jntadr(self.m).offset(b as isize) } }
    pub fn body_mocapid(&self, b: i32) -> i32 { unsafe { *shim_body_mocapid(self.m).offset(b as isize) } }
    pub fn geom_bodyid(&self, g: i32) -> i32 { unsafe { *shim_geom_bodyid(self.m).offset(g as isize) } }
    pub fn geom_contype(&self, g: i32) -> i32 { unsafe { *shim_geom_contype(self.m).offset(g as isize) } }

    pub fn set_eq_data0(&mut self, eq_id: i32, val: f64) {
        unsafe { shim_set_eq_data0(self.m, eq_id, val) }
    }

    pub fn set_dof_frictionloss(&mut self, dof: usize, val: f64) {
        unsafe { *shim_dof_frictionloss(self.m).add(dof) = val }
    }

    pub fn qpos(&self) -> &[f64] { unsafe { std::slice::from_raw_parts(shim_qpos(self.d), self.nq()) } }
    pub fn qpos_mut(&mut self) -> &mut [f64] { unsafe { std::slice::from_raw_parts_mut(shim_qpos(self.d), self.nq()) } }
    pub fn qvel(&self) -> &[f64] { unsafe { std::slice::from_raw_parts(shim_qvel(self.d), self.nv()) } }
    pub fn ctrl_mut(&mut self) -> &mut [f64] { unsafe { std::slice::from_raw_parts_mut(shim_ctrl(self.d), self.nu()) } }
    pub fn ctrl(&self) -> &[f64] { unsafe { std::slice::from_raw_parts(shim_ctrl(self.d), self.nu()) } }

    pub fn xpos(&self, b: i32) -> [f64; 3] {
        unsafe {
            let p = shim_xpos(self.d).offset((3 * b) as isize);
            [*p, *p.offset(1), *p.offset(2)]
        }
    }

    pub fn xmat(&self, b: i32) -> [f64; 9] {
        unsafe {
            let p = shim_xmat(self.d).offset((9 * b) as isize);
            let mut out = [0.0; 9];
            std::ptr::copy_nonoverlapping(p, out.as_mut_ptr(), 9);
            out
        }
    }

    pub fn xanchor(&self, j: i32) -> [f64; 3] {
        unsafe {
            let p = shim_xanchor(self.d).offset((3 * j) as isize);
            [*p, *p.offset(1), *p.offset(2)]
        }
    }

    pub fn xanchor_of(&self, d: *mut MjData, j: i32) -> [f64; 3] {
        unsafe {
            let p = shim_xanchor(d).offset((3 * j) as isize);
            [*p, *p.offset(1), *p.offset(2)]
        }
    }

    pub fn xmat_of(&self, d: *mut MjData, b: i32) -> [f64; 9] {
        unsafe {
            let p = shim_xmat(d).offset((9 * b) as isize);
            let mut out = [0.0; 9];
            std::ptr::copy_nonoverlapping(p, out.as_mut_ptr(), 9);
            out
        }
    }

    pub fn qpos_of_mut(&self, d: *mut MjData) -> &mut [f64] {
        unsafe { std::slice::from_raw_parts_mut(shim_qpos(d), self.nq()) }
    }

    pub fn subtree_com(&self, b: i32) -> [f64; 3] {
        unsafe {
            let p = shim_subtree_com(self.d).offset((3 * b) as isize);
            [*p, *p.offset(1), *p.offset(2)]
        }
    }

    pub fn ten_length(&self, t: i32) -> f64 { unsafe { *shim_ten_length(self.d).offset(t as isize) } }
    pub fn actuator_force(&self, act: i32) -> f64 { unsafe { *shim_actuator_force(self.d).offset(act as isize) } }

    pub fn set_xfrc(&mut self, b: i32, f3: [f64; 3]) {
        unsafe {
            let p = shim_xfrc_applied(self.d).offset((6 * b) as isize);
            *p = f3[0];
            *p.offset(1) = f3[1];
            *p.offset(2) = f3[2];
        }
    }

    pub fn eq_active(&self, eq_id: i32) -> bool { unsafe { shim_get_eq_active(self.d, eq_id) != 0 } }
    pub fn set_eq_active(&mut self, eq_id: i32, on: bool) {
        unsafe { shim_set_eq_active(self.d, eq_id, if on { 1 } else { 0 }) }
    }

    pub fn efc_type(&self) -> &[c_int] { unsafe { std::slice::from_raw_parts(shim_efc_type(self.d), self.nefc()) } }
    pub fn efc_id(&self) -> &[c_int] { unsafe { std::slice::from_raw_parts(shim_efc_id(self.d), self.nefc()) } }
    pub fn efc_force(&self) -> &[f64] { unsafe { std::slice::from_raw_parts(shim_efc_force(self.d), self.nefc()) } }

    pub fn contact_info(&self, idx: i32) -> (i32, i32, [f64; 3]) {
        let (mut g1, mut g2, mut pos) = (0, 0, [0.0; 3]);
        unsafe { shim_contact_info(self.d, idx, &mut g1, &mut g2, pos.as_mut_ptr()) };
        (g1, g2, pos)
    }

    pub fn contact_force(&self, idx: i32) -> [f64; 6] {
        let mut f6 = [0.0; 6];
        unsafe { shim_contact_force(self.m, self.d, idx, f6.as_mut_ptr()) };
        f6
    }

    pub fn sensor_adr(&self, sid: i32) -> usize { unsafe { *shim_sensor_adr(self.m).offset(sid as isize) as usize } }
    pub fn sensor_dim(&self, sid: i32) -> usize { unsafe { *shim_sensor_dim(self.m).offset(sid as isize) as usize } }
    pub fn nsensordata(&self) -> usize { unsafe { shim_nsensordata(self.m) as usize } }
    pub fn sensordata(&self) -> &[f64] {
        unsafe { std::slice::from_raw_parts(shim_sensordata(self.d), self.nsensordata()) }
    }
    pub fn xquat(&self, b: i32) -> [f64; 4] {
        unsafe {
            let p = shim_xquat(self.d).offset((4 * b) as isize);
            [*p, *p.offset(1), *p.offset(2), *p.offset(3)]
        }
    }
}

impl Drop for ModelData {
    fn drop(&mut self) {
        unsafe {
            shim_delete_data(self.d);
            shim_delete_model(self.m);
        }
    }
}
