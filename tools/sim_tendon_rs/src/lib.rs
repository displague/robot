use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_double, c_int};
use std::path::Path;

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
    fn shim_make_data(m: *const MjModel) -> *mut MjData;
    fn shim_delete_data(d: *mut MjData);
    fn shim_delete_model(m: *mut MjModel);
    fn shim_reset_data(m: *const MjModel, d: *mut MjData);
    fn shim_forward(m: *const MjModel, d: *mut MjData);
    fn shim_step(m: *const MjModel, d: *mut MjData);
    fn shim_name2id(m: *const MjModel, typ: c_int, name: *const c_char) -> c_int;
    fn shim_opt_timestep(m: *const MjModel) -> c_double;
    fn shim_set_noslip(m: *mut MjModel, iters: c_int);
    fn shim_nbody(m: *const MjModel) -> c_int;
    fn shim_nq(m: *const MjModel) -> c_int;
    fn shim_nv(m: *const MjModel) -> c_int;
    fn shim_nu(m: *const MjModel) -> c_int;
    fn shim_ntendon(m: *const MjModel) -> c_int;
    fn shim_time(d: *const MjData) -> c_double;
    fn shim_xpos(d: *mut MjData) -> *mut c_double;
}

pub struct Sim {
    m: *mut MjModel,
    d: *mut MjData,
}

unsafe impl Send for Sim {}

impl Sim {
    pub fn load_xml(path: &Path) -> Result<Self, String> {
        let cpath = CString::new(path.to_str().ok_or("invalid path")?)
            .map_err(|e| e.to_string())?;
        let mut err = [0 as c_char; 1024];
        let m = unsafe { shim_load_xml(cpath.as_ptr(), err.as_mut_ptr(), err.len() as c_int) };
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

    pub fn reset(&mut self) {
        unsafe {
            shim_reset_data(self.m, self.d);
            shim_forward(self.m, self.d);
        }
    }

    pub fn step(&mut self) {
        unsafe { shim_step(self.m, self.d) };
    }

    pub fn set_noslip(&mut self, iters: i32) {
        unsafe { shim_set_noslip(self.m, iters) };
    }

    pub fn time(&self) -> f64 {
        unsafe { shim_time(self.d) }
    }

    pub fn timestep(&self) -> f64 {
        unsafe { shim_opt_timestep(self.m) }
    }

    pub fn dims(&self) -> (i32, i32, i32, i32, i32) {
        unsafe {
            (
                shim_nbody(self.m),
                shim_nq(self.m),
                shim_nv(self.m),
                shim_nu(self.m),
                shim_ntendon(self.m),
            )
        }
    }

    pub fn body_id(&self, name: &str) -> i32 {
        let cname = CString::new(name).unwrap();
        unsafe { shim_name2id(self.m, 1, cname.as_ptr()) } // mjOBJ_BODY == 1
    }

    pub fn body_z(&self, body_id: i32) -> f64 {
        unsafe { *shim_xpos(self.d).offset((body_id * 3 + 2) as isize) }
    }
}

impl Drop for Sim {
    fn drop(&mut self) {
        unsafe {
            shim_delete_data(self.d);
            shim_delete_model(self.m);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn loads_robot_xml_and_steps() {
        let xml = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../sim/robot.xml");
        let mut sim = Sim::load_xml(&xml).expect("load robot.xml");
        sim.reset();
        let (nbody, nq, nv, nu, ntendon) = sim.dims();
        assert!(nbody > 10);
        assert!(nq > 10);
        assert!(nv > 10);
        assert!(nu > 10);
        assert!(ntendon > 10);
        let pelvis = sim.body_id("pelvis");
        assert!(pelvis >= 0);
        sim.step();
        assert!(sim.time() > 0.0);
        assert!(sim.body_z(pelvis) > 0.5);
    }
}
