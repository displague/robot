use std::collections::HashMap;
use std::path::Path;
use std::process::Command;

use crate::config::Config;
use crate::mj::{ModelData, OBJ_ACTUATOR, OBJ_BODY, OBJ_EQUALITY, OBJ_GEOM, OBJ_JOINT, OBJ_SENSOR, OBJ_TENDON};

#[derive(Clone, Debug)]
pub struct WinchParams {
    pub r_p: f64,
    pub r_d: f64,
    pub tackle: f64,
    pub k: f64,
    pub pre: f64,
    pub t_clutch: f64,
    pub t_hold: f64,
    pub t_stall: f64,
    pub w_noload: f64,
    pub i_stall: f64,
    pub volt: f64,
    pub r_ohm: f64,
    pub eta: f64,
    pub bldc: bool,
    pub f_cont: f64,
    pub break_n: f64,
    pub kg_scale: f64,
    pub cont_fraction: f64,
}

#[derive(Clone, Debug, Default)]
pub struct WinchStats {
    pub f_a: f64,
    pub f_b: f64,
    pub slack_a: usize,
    pub slack_b: usize,
    pub slip: f64,
    pub tq: f64,
    pub over: usize,
    pub e_j: f64,
    pub hot: f64,
    pub hot_max: f64,
    pub locked: usize,
    pub n: usize,
}

#[derive(Clone, Debug)]
pub struct Winch {
    pub name: String,
    pub bone: String,
    pub axis: String,
    pub side: Option<usize>, // 0=L, 1=R
    pub p: WinchParams,
    pub q: usize,
    pub dq: usize,
    pub gq: usize,
    pub gdof: usize,
    pub t_a: i32,
    pub t_b: i32,
    pub t_c: i32,
    pub act: i32,
    pub eq_stick: i32,
    pub eq_lock: i32,
    pub ddof: usize,
    pub dq_: usize,
    pub lo: f64,
    pub hi: f64,
    pub trim: f64,
    pub locked: bool,
    pub slipping: bool,
    pub backdriven: usize,
    pub stats: WinchStats,
}

pub struct ModelBundle {
    pub xml: String,
    pub winches: Vec<(String, WinchParams)>,
}

pub fn export_model_bundle(repo_root: &Path, stiff_mini: bool, masses_path: Option<&Path>) -> Result<ModelBundle, String> {
    let script = repo_root.join("tools/sim_tendon_rs/export_model.py");
    let mut cmd = Command::new(
        std::env::var("SIM_PYTHON").unwrap_or_else(|_| "python3".to_string()),
    );
    cmd.arg(&script);
    if stiff_mini {
        cmd.arg("--stiff-mini");
    }
    cmd.current_dir(repo_root);
    if let Some(mp) = masses_path {
        cmd.env("ROBOT_MASSES", mp);
    } else {
        cmd.env("ROBOT_MASSES", "");
    }
    let out = cmd.output().map_err(|e| format!("run export_model.py: {e}"))?;
    if !out.status.success() {
        return Err(format!(
            "export_model.py failed: {}",
            String::from_utf8_lossy(&out.stderr)
        ));
    }
    parse_bundle(&out.stdout)
}

fn parse_bundle(bytes: &[u8]) -> Result<ModelBundle, String> {
    let mut pos = 0;
    let mut read_line = || -> Result<String, String> {
        let nl = bytes[pos..]
            .iter()
            .position(|&b| b == b'\n')
            .ok_or("unexpected EOF in model bundle")?;
        let s = String::from_utf8_lossy(&bytes[pos..pos + nl]).into_owned();
        pos += nl + 1;
        Ok(s)
    };
    let hdr = read_line()?;
    let n: usize = hdr
        .strip_prefix("WINCHES ")
        .ok_or("missing WINCHES header")?
        .parse()
        .map_err(|_| "bad WINCHES count")?;
    let mut winches = Vec::with_capacity(n);
    for _ in 0..n {
        let line = read_line()?;
        let parts: Vec<&str> = line.split(' ').collect();
        if parts.len() != 20 {
            return Err(format!("bad winch line: {line}"));
        }
        let f = |i: usize| -> Result<f64, String> {
            parts[i].parse().map_err(|_| format!("bad float {} in {line}", parts[i]))
        };
        let p = WinchParams {
            r_p: f(2)?,
            r_d: f(3)?,
            tackle: f(4)?,
            k: f(5)?,
            pre: f(6)?,
            t_clutch: f(7)?,
            t_hold: f(8)?,
            t_stall: f(9)?,
            w_noload: f(10)?,
            i_stall: f(11)?,
            volt: f(12)?,
            r_ohm: f(13)?,
            eta: f(14)?,
            bldc: parts[15] == "1",
            f_cont: f(16)?,
            break_n: f(17)?,
            kg_scale: f(18)?,
            cont_fraction: f(19)?,
        };
        winches.push((parts[0].to_string(), p));
    }
    let xml_hdr = read_line()?;
    let xml_len: usize = xml_hdr
        .strip_prefix("XML ")
        .ok_or("missing XML header")?
        .parse()
        .map_err(|_| "bad XML len")?;
    let xml = String::from_utf8(bytes[pos..pos + xml_len].to_vec())
        .map_err(|e| format!("invalid utf8 xml: {e}"))?;
    Ok(ModelBundle { xml, winches })
}

pub struct Rig {
    pub cfg: Config,
    pub md: ModelData,
    pub w: Vec<Winch>,
    pub by_name: HashMap<String, usize>,
    pub pelvis: i32,
    pub head: i32,
    pub head_imu_sensors: [Option<(usize, usize)>; 3],
    pub feet: [i32; 2],
    pub floor: i32,
    pub root: i32,
    pub mass: f64,
    pub leg: f64,
    pub thigh_len: f64,
    pub shank_len: f64,
    pub feet0: [f64; 2],

    pub lock_enabled: bool,
    pub balance: bool,
    pub still_gate: bool,
    pub steps: usize,
    pub target: Vec<f64>,
    pub applied: Vec<f64>,

    pub ankle_offset: f64,
    pub ankle_roll: [Option<f64>; 2],
    pub hip_lean: f64,
    pub hip_shift: f64,
    pub single_prev: bool,
    pub shift_hold: f64,
    pub swing_free: bool,
    pub swing_roll_f: Option<f64>,
    pub grounded: [bool; 2],
    pub unload_t: [f64; 2],
    pub ank_w: [f64; 2],
    pub load_f: [f64; 2],
    pub ankle_off: [f64; 2],
    pub swing: Option<usize>, // 0=L, 1=R
    pub swing_land: bool,
    pub swing_parallel: bool,
    pub knee_tau: [Option<f64>; 2],
    pub com_bias: [f64; 2],
    pub hip_roll_cmd: [f64; 2],
    pub quiet: f64,
    pub off_prev: f64,
    pub hip_i: f64,
    pub still: f64,
    pub lean_q: f64,
    pub v_prev: [f64; 2],
    pub dist: [f64; 2],
    pub lean: [f64; 2],
    pub lean_xy: [f64; 2],
    pub dist_ref: [f64; 2],
    pub com_f: Option<[f64; 2]>,
    pub com_v: [f64; 2],
    pub cp_i: [f64; 2],
    pub roll_i: f64,
    pub weight: [f64; 2],
    pub com_share: [f64; 2],
    pub com_margin: [f64; 2],
    pub cop_cmd: [f64; 2],
    pub e_prev: Option<[f64; 2]>,
    pub ss_i: f64,

    // Fall hook tracking (for step_sweep)
    pub phase: String,
    pub fell_phase: Option<String>,
    pub trace: Option<std::io::BufWriter<std::fs::File>>,
}

impl Rig {
    pub fn new(bundle: &ModelBundle, cfg: Config) -> Result<Self, String> {
        let mut md = ModelData::load_xml_string(&bundle.xml)?;
        md.set_noslip(cfg.noslip);
        if let Some(mu) = cfg.floor_mu {
            md.set_floor_mu(mu);
        }
        let mut w = Vec::with_capacity(bundle.winches.len());
        let mut by_name = HashMap::new();
        for (idx, (name, p)) in bundle.winches.iter().enumerate() {
            let jid = md.name2id(OBJ_JOINT, name);
            let gid = md.name2id(OBJ_JOINT, &format!("{name}_gear"));
            let d_jid = md.name2id(OBJ_JOINT, &format!("{name}_drum"));
            let bone = name.split('_').next().unwrap().split('.').next().unwrap().to_string();
            let axis = name.split('_').last().unwrap().to_string();
            let side = if name.contains(".L_") {
                Some(0)
            } else if name.contains(".R_") {
                Some(1)
            } else {
                None
            };
            let rng = md.jnt_range(jid);
            w.push(Winch {
                name: name.clone(),
                bone,
                axis,
                side,
                p: p.clone(),
                q: md.jnt_qposadr(jid),
                dq: md.jnt_dofadr(jid),
                gq: md.jnt_qposadr(gid),
                gdof: md.jnt_dofadr(gid),
                t_a: md.name2id(OBJ_TENDON, &format!("{name}_lineA")),
                t_b: md.name2id(OBJ_TENDON, &format!("{name}_lineB")),
                t_c: md.name2id(OBJ_TENDON, &format!("{name}_clutch")),
                act: md.name2id(OBJ_ACTUATOR, &format!("{name}_motor")),
                eq_stick: md.name2id(OBJ_EQUALITY, &format!("{name}_stick")),
                eq_lock: md.name2id(OBJ_EQUALITY, &format!("{name}_lock")),
                ddof: md.jnt_dofadr(d_jid),
                dq_: md.jnt_qposadr(d_jid),
                lo: rng[0],
                hi: rng[1],
                trim: 0.0,
                locked: false,
                slipping: false,
                backdriven: 0,
                stats: WinchStats::default(),
            });
            by_name.insert(name.clone(), idx);
        }
        let pelvis = md.name2id(OBJ_BODY, "pelvis");
        let head = md.name2id(OBJ_BODY, "head");
        let head_imu_sensors = [
            "head_imu_quat",
            "head_imu_gyro",
            "head_imu_acc",
        ]
        .map(|n| {
            let sid = md.name2id(OBJ_SENSOR, n);
            if sid >= 0 { Some((md.sensor_adr(sid), md.sensor_dim(sid))) } else { None }
        });
        let feet = [md.name2id(OBJ_BODY, "foot.L"), md.name2id(OBJ_BODY, "foot.R")];
        let floor = md.name2id(OBJ_GEOM, "floor");
        let root = md.body_rootid(pelvis);
        let mut mass = 0.0;
        for b in 0..md.nbody() as i32 {
            let bname = md.id2name(OBJ_BODY, b);
            if md.body_mocapid(b) < 0
                && !bname.starts_with("item.")
                && (md.body_rootid(b) == 0 || md.body_rootid(b) == root)
            {
                mass += md.body_mass(b);
            }
        }
        let nw = w.len();
        let mut rig = Self {
            cfg,
            md,
            w,
            by_name,
            pelvis,
            head,
            head_imu_sensors,
            feet,
            floor,
            root,
            mass,
            leg: 0.0,
            thigh_len: 0.0,
            shank_len: 0.0,
            feet0: [0.0, 0.0],
            lock_enabled: true,
            balance: true,
            still_gate: false,
            steps: 0,
            target: vec![0.0; nw],
            applied: vec![0.0; nw],
            ankle_offset: 0.0,
            ankle_roll: [Some(0.0), Some(0.0)],
            hip_lean: 0.0,
            hip_shift: 0.0,
            single_prev: false,
            shift_hold: 0.0,
            swing_free: false,
            swing_roll_f: None,
            grounded: [true, true],
            unload_t: [0.0, 0.0],
            ank_w: [1.0, 1.0],
            load_f: [0.5 * mass * 9.81; 2],
            ankle_off: [0.0; 2],
            swing: None,
            swing_land: false,
            swing_parallel: false,
            knee_tau: [None, None],
            com_bias: [0.0, 0.0],
            hip_roll_cmd: [0.0, 0.0],
            quiet: 0.0,
            off_prev: 0.0,
            hip_i: 0.0,
            still: 0.0,
            lean_q: 0.0,
            v_prev: [0.0, 0.0],
            dist: [0.0, 0.0],
            lean: [0.0, 0.0],
            lean_xy: [0.0, 0.0],
            dist_ref: [0.0, 0.0],
            com_f: None,
            com_v: [0.0, 0.0],
            cp_i: [0.0, 0.0],
            roll_i: 0.0,
            weight: [0.5, 0.5],
            com_share: [0.5, 0.5],
            com_margin: [0.0, 0.0],
            cop_cmd: [0.0, 0.0],
            e_prev: None,
            ss_i: 0.0,
            phase: String::new(),
            fell_phase: None,
            trace: None,
        };
        rig.reset();
        rig.md.forward();
        let f0 = rig.md.xpos(rig.feet[0]);
        let f1 = rig.md.xpos(rig.feet[1]);
        rig.feet0 = [0.5 * (f0[0] + f1[0]), 0.5 * (f0[1] + f1[1])];
        let th_j = rig.md.name2id(OBJ_JOINT, "thigh.L_pitch");
        let sh_j = rig.md.name2id(OBJ_JOINT, "shank.L_pitch");
        let ft_j = rig.md.name2id(OBJ_JOINT, "foot.L_pitch");
        let p_th = rig.md.xanchor(th_j);
        let p_sh = rig.md.xanchor(sh_j);
        let p_ft = rig.md.xanchor(ft_j);
        rig.leg = norm3(sub3(p_th, p_ft));
        rig.thigh_len = norm3(sub3(p_th, p_sh));
        rig.shank_len = norm3(sub3(p_sh, p_ft));
        Ok(rig)
    }

    pub fn torque_to_angle(&self, winch_name: &str, tau: f64) -> f64 {
        let p = &self.w[self.by_name[winch_name]].p;
        let n_rp = p.tackle * p.r_p;
        let k_both = 2.0 * p.k * n_rp * n_rp;
        let tau_lin = 2.0 * p.pre * n_rp;
        let a = tau.abs();
        if a <= tau_lin {
            tau / k_both
        } else {
            (tau_lin / k_both + (a - tau_lin) / (k_both / 2.0)).copysign(tau)
        }
    }

    pub fn reset(&mut self) {
        let th = -self.cfg.stand_lean;
        let ankle_z = 0.08;
        self.md.reset();
        {
            let qp = self.md.qpos_mut();
            qp[0] = 0.0;
            qp[1] = -(0.95 - ankle_z) * th.sin();
            qp[2] = ankle_z + (0.95 - ankle_z) * th.cos() + 0.01;
            qp[3] = (th / 2.0).cos();
            qp[4] = (th / 2.0).sin();
            qp[5] = 0.0;
            qp[6] = 0.0;
        }
        let pre = self.torque_to_angle("foot.L_pitch", self.mass * 9.81 * -self.cfg.sole_centre[1] / 2.0);
        for w in &self.w {
            if w.name.starts_with("foot.") && w.name.ends_with("_pitch") {
                let ratio = w.p.tackle * w.p.r_p / w.p.r_d;
                let qp = self.md.qpos_mut();
                qp[w.q] = self.cfg.stand_lean;
                let v = ratio * (self.cfg.stand_lean + pre);
                qp[w.gq] = v;
                qp[w.dq_] = v;
            }
        }
        self.steps = 0;
        for (i, w) in self.w.iter_mut().enumerate() {
            w.stats = WinchStats::default();
            w.trim = 0.0;
            w.locked = false;
            w.slipping = false;
            w.backdriven = 0;
            let tgt = if w.name.starts_with("foot.") && w.name.ends_with("_pitch") {
                self.cfg.stand_lean
            } else {
                0.0
            };
            self.target[i] = tgt;
            self.applied[i] = tgt;
        }
        for i in 0..self.w.len() {
            let eq_stick = self.w[i].eq_stick;
            let eq_lock = self.w[i].eq_lock;
            let gq_val = self.md.qpos()[self.w[i].gq];
            let gdof = self.w[i].gdof;
            self.md.set_eq_data0(eq_stick, 0.0);
            self.md.set_eq_data0(eq_lock, gq_val);
            self.md.set_eq_active(eq_stick, true);
            self.md.set_eq_active(eq_lock, false);
            self.md.set_dof_frictionloss(gdof, 0.0);
        }
        self.ankle_offset = pre;
        self.ankle_roll = [Some(0.0), Some(0.0)];
        self.hip_lean = 0.0;
        self.hip_shift = 0.0;
        self.single_prev = false;
        self.shift_hold = 0.0;
        self.swing_free = false;
        self.swing_roll_f = None;
        self.grounded = [true, true];
        self.unload_t = [0.0, 0.0];
        self.ank_w = [1.0, 1.0];
        self.load_f = [0.5 * self.mass * 9.81; 2];
        self.ankle_off = [pre, pre];
        self.swing = None;
        self.swing_land = false;
        self.swing_parallel = false;
        self.knee_tau = [None, None];
        self.com_bias = [0.0, 0.0];
        self.hip_roll_cmd = [0.0, 0.0];
        self.quiet = 0.0;
        self.off_prev = pre;
        self.hip_i = 0.0;
        self.still = 0.0;
        self.lean_q = 0.0;
        self.v_prev = [0.0, 0.0];
        self.dist = [0.0, 0.0];
        self.lean = [0.0, 0.0];
        self.lean_xy = [0.0, 0.0];
        self.dist_ref = [0.0, 0.0];
        self.com_f = None;
        self.com_v = [0.0, 0.0];
        self.cp_i = [0.0, 0.0];
        self.roll_i = 0.0;
        self.weight = [0.5, 0.5];
        self.com_share = [0.5, 0.5];
        self.com_margin = [0.0, 0.0];
        self.cop_cmd = [0.0, 0.0];
        self.lock_enabled = true;
        self.balance = true;
        self.still_gate = false;
        self.e_prev = None;
        self.ss_i = 0.0;
        self.phase.clear();
        self.fell_phase = None;
        self.md.forward();
    }

    pub fn line_force(&self, t: i32) -> f64 {
        let hi = self.md.tendon_lengthspring(t)[1];
        (self.md.tendon_stiffness(t) * (self.md.ten_length(t) - hi)).max(0.0)
    }

    pub fn head_imu(&self) -> ([f64; 4], [f64; 3], [f64; 3]) {
        let sd = self.md.sensordata();
        let quat = if let Some((adr, _)) = self.head_imu_sensors[0] {
            [sd[adr], sd[adr + 1], sd[adr + 2], sd[adr + 3]]
        } else {
            self.md.xquat(self.head)
        };
        let gyro = if let Some((adr, _)) = self.head_imu_sensors[1] {
            [sd[adr], sd[adr + 1], sd[adr + 2]]
        } else {
            [0.0, 0.0, 0.0]
        };
        let acc = if let Some((adr, _)) = self.head_imu_sensors[2] {
            [sd[adr], sd[adr + 1], sd[adr + 2]]
        } else {
            [0.0, 0.0, 9.81]
        };
        (quat, gyro, acc)
    }

    pub fn cop(&self) -> (Option<[f64; 2]>, [f64; 2]) {
        let mut num = [0.0, 0.0];
        let mut den = 0.0;
        let mut loads = [0.0, 0.0];
        let ncon = self.md.ncon() as i32;
        for i in 0..ncon {
            let (g1, g2, pos) = self.md.contact_info(i);
            if g1 != self.floor && g2 != self.floor {
                continue;
            }
            let other = if g1 == self.floor { g2 } else { g1 };
            if (self.md.geom_contype(other) & 2) != 0 {
                continue;
            }
            let f6 = self.md.contact_force(i);
            let fn_ = f6[0];
            num[0] += fn_ * pos[0];
            num[1] += fn_ * pos[1];
            den += fn_;
            let ob = self.md.geom_bodyid(other);
            for (k, &fb) in self.feet.iter().enumerate() {
                if ob == fb {
                    loads[k] += fn_;
                }
            }
        }
        let cop = if den > 1.0 {
            Some([num[0] / den, num[1] / den])
        } else {
            None
        };
        (cop, loads)
    }

    pub fn soles(&mut self, update: bool) -> [([f64; 3], bool); 2] {
        let (_, loads) = self.cop();
        let dt = self.md.timestep();
        let mut out = [([0.0; 3], false); 2];
        for i in 0..2 {
            let b = self.feet[i];
            let xp = self.md.xpos(b);
            let xm = self.md.xmat(b);
            let sc = self.cfg.sole_centre;
            let c = [
                xp[0] + xm[0] * sc[0] + xm[1] * sc[1] + xm[2] * sc[2],
                xp[1] + xm[3] * sc[0] + xm[4] * sc[1] + xm[5] * sc[2],
                xp[2] + xm[6] * sc[0] + xm[7] * sc[1] + xm[8] * sc[2],
            ];
            if update {
                let thr = (if self.grounded[i] {
                    self.cfg.ground_load
                } else {
                    3.0 * self.cfg.ground_load
                }) * self.mass
                    * 9.81;
                self.unload_t[i] = if loads[i] <= thr { self.unload_t[i] + dt } else { 0.0 };
                let sw = self.swing == Some(i);
                self.grounded[i] = !sw && (loads[i] > thr || self.unload_t[i] < self.cfg.unload_t);
            }
            out[i] = (c, self.grounded[i]);
        }
        out
    }

    pub fn support(&mut self) -> ([f64; 2], f64, f64) {
        let com = self.md.subtree_com(self.pelvis);
        let s = self.soles(false);
        let mut wts = [
            if s[0].1 { self.weight[0] } else { 0.0 },
            if s[1].1 { self.weight[1] } else { 0.0 },
        ];
        if wts[0] + wts[1] <= 0.0 {
            wts = [if s[0].1 { 1.0 } else { 0.0 }, if s[1].1 { 1.0 } else { 0.0 }];
        }
        let sw = wts[0] + wts[1];
        if sw <= 0.0 {
            return ([0.0, 0.0], -1.0, -1.0);
        }
        let ref_ = [
            (wts[0] * s[0].0[0] + wts[1] * s[1].0[0]) / sw,
            (wts[0] * s[0].0[1] + wts[1] * s[1].0[1]) / sw,
        ];
        let e = [
            com[0] - ref_[0] - self.com_bias[0],
            com[1] - ref_[1] - self.com_bias[1] - self.cfg.com_ref_back,
        ];
        (
            e,
            (ref_[1] + self.cfg.sole_half[1]) - com[1],
            com[1] - (ref_[1] - self.cfg.sole_half[1]),
        )
    }

    pub fn balance_loop(&mut self) {
        let dt = self.md.timestep();
        let (e, heel, toe) = self.support();
        self.com_margin = [heel, toe];
        let com = self.md.subtree_com(self.pelvis);
        if self.com_f.is_none() {
            self.com_f = Some(e);
            self.e_prev = Some([com[0], com[1]]);
        }
        let a = dt / (self.cfg.bal_tau + dt);
        let ep = self.e_prev.unwrap();
        self.com_v = [
            (1.0 - a) * self.com_v[0] + a * (com[0] - ep[0]) / dt,
            (1.0 - a) * self.com_v[1] + a * (com[1] - ep[1]) / dt,
        ];
        self.e_prev = Some([com[0], com[1]]);
        let cf = self.com_f.unwrap();
        self.com_f = Some([cf[0] + a * (e[0] - cf[0]), cf[1] + a * (e[1] - cf[1])]);
        let com_f = self.com_f.unwrap();

        if !(self.balance && self.md.time() > self.cfg.bal_start) {
            if self.still_gate {
                let v = (self.com_v[0] * self.com_v[0] + self.com_v[1] * self.com_v[1]).sqrt();
                if v > self.cfg.lock_release_v {
                    self.still = 0.0;
                } else if v < self.cfg.lock_still_v.unwrap_or(1e9) {
                    self.still += dt;
                }
            }
            return;
        }

        let s = self.soles(false);
        let mut grounded_c = Vec::with_capacity(2);
        for (i, &(c, on)) in s.iter().enumerate() {
            self.ank_w[i] = if self.swing == Some(i) {
                0.0
            } else {
                (self.ank_w[i] + dt / self.cfg.ankle_blend).min(1.0)
            };
            if on {
                grounded_c.push(c);
            }
        }
        if grounded_c.is_empty() {
            return;
        }
        let mass = self.mass;
        let ref_ = [com[0] - e[0], com[1] - e[1]];
        let h = (com[2] - 0.08).max(0.3);
        let omega = (9.81 / h).sqrt();
        let acc = [
            (self.com_v[0] - self.v_prev[0]) / dt,
            (self.com_v[1] - self.v_prev[1]) / dt,
        ];
        self.v_prev = self.com_v;
        let (cop_meas, loads) = self.cop();
        for i in 0..2 {
            self.load_f[i] += a * (loads[i] - self.load_f[i]);
        }
        if let Some(cm) = cop_meas {
            let resid = [
                acc[0] / (omega * omega) - (com_f[0] - (cm[0] - ref_[0])),
                acc[1] / (omega * omega) - (com_f[1] - (cm[1] - ref_[1])),
            ];
            let dob_tau = if grounded_c.len() == 1 {
                self.cfg.dob_tau_ss
            } else {
                self.cfg.dob_tau
            };
            let b = dt / (dob_tau + dt);
            for k in 0..2 {
                self.dist[k] = (self.dist[k] + b * (resid[k] - self.dist[k]))
                    .clamp(-self.cfg.dob_max, self.cfg.dob_max);
            }
        }
        let mut cp = [
            com_f[0] + self.dist[0] + self.com_v[0] / omega,
            com_f[1] + self.dist[1] + self.com_v[1] / omega,
        ];
        if self.cfg.head_imu_gain != 0.0 {
            let (_, hg, _) = self.head_imu();
            cp[0] += self.cfg.head_imu_gain * hg[1];
            cp[1] -= self.cfg.head_imu_gain * hg[0];
        }
        if self.cfg.lean {
            let kx = dt / (self.cfg.lean_tau_x + dt);
            let ky = dt / (self.cfg.lean_tau + dt);
            self.lean[0] = (self.lean[0] + kx * (self.dist[0] - self.lean[0]))
                .clamp(-self.cfg.lean_max, self.cfg.lean_max);
            self.lean[1] = (self.lean[1] + ky * (self.dist[1] - self.lean[1]))
                .clamp(-self.cfg.lean_max, self.cfg.lean_max);
        }
        let lean = if self.cfg.lean {
            let f = |v: f64| {
                let mag = ((v.abs() - self.cfg.lean_dead) * self.cfg.lean_max
                    / (self.cfg.lean_max - self.cfg.lean_dead))
                    .clamp(0.0, self.cfg.lean_max);
                mag.copysign(v)
            };
            [if self.lean[0] == 0.0 { 0.0 } else { f(self.lean[0]) },
             if self.lean[1] == 0.0 { 0.0 } else { f(self.lean[1]) }]
        } else {
            [0.0, 0.0]
        };
        for k in 0..2 {
            self.cp_i[k] = (self.cp_i[k] + self.cfg.cp_ki * (com_f[k] + lean[k]) * dt)
                .clamp(-self.cfg.cp_imax, self.cfg.cp_imax);
        }
        let dy = if grounded_c.len() == 2 {
            (grounded_c[0][1] - grounded_c[1][1]).abs()
        } else {
            0.0
        };
        self.lean_xy = [if self.cfg.lean_lateral { lean[0] } else { 0.0 }, lean[1]];
        let want_q = if self.cfg.lean_stagger != 0.0 {
            -lean[1] / h * (1.0 - dy / self.cfg.lean_stagger).clamp(0.0, 1.0)
        } else {
            -lean[1] / h
        };
        self.lean_q += (want_q - self.lean_q).clamp(-self.cfg.lean_slew * dt, self.cfg.lean_slew * dt);
        let p = [
            (1.0 + self.cfg.cp_gain_x) * cp[0] + self.cp_i[0],
            (1.0 + self.cfg.cp_gain) * cp[1] + self.cp_i[1],
        ];
        let min_x = grounded_c.iter().map(|c| c[0]).fold(f64::INFINITY, f64::min);
        let max_x = grounded_c.iter().map(|c| c[0]).fold(f64::NEG_INFINITY, f64::max);
        let min_y = grounded_c.iter().map(|c| c[1]).fold(f64::INFINITY, f64::min);
        let max_y = grounded_c.iter().map(|c| c[1]).fold(f64::NEG_INFINITY, f64::max);
        let lim_x = (
            min_x - self.cfg.sole_half[0] + self.cfg.cop_limit_x - ref_[0],
            max_x + self.cfg.sole_half[0] - self.cfg.cop_limit_x - ref_[0],
        );
        let lim_y = (
            min_y - self.cfg.sole_half[1] + self.cfg.cop_margin_y - ref_[1],
            max_y + self.cfg.sole_half[1] - self.cfg.cop_margin_y - ref_[1],
        );
        let p_y = p[1].clamp(lim_y.0, lim_y.1);
        let p_x = p[0].clamp(lim_x.0, lim_x.1);
        let single = grounded_c.len() == 1;
        self.cop_cmd = [ref_[0] + p_x, ref_[1] + p_y];

        let mut ay_sum = 0.0;
        let mut ay_cnt = 0.0;
        for (i, &(_, on)) in s.iter().enumerate() {
            if on {
                ay_sum += self.md.xpos(self.feet[i])[1];
                ay_cnt += 1.0;
            }
        }
        let ankle_y = ay_sum / ay_cnt;
        let tau_y = mass * 9.81 * (ankle_y - (ref_[1] + p_y));
        let seg = [s[1].0[0] - s[0].0[0], s[1].0[1] - s[0].0[1]];
        let seg_sq = (seg[0] * seg[0] + seg[1] * seg[1]).max(1e-6);
        let lam = (((com[0] - s[0].0[0]) * seg[0] + (com[1] - s[0].0[1]) * seg[1]) / seg_sq).clamp(0.0, 1.0);
        self.com_share = [1.0 - lam, lam];
        let share = [self.ank_w[0] * (1.0 - lam), self.ank_w[1] * lam];
        let tot = share[0] + share[1];
        let sides_p = ["foot.L_pitch", "foot.R_pitch"];
        for i in 0..2 {
            let tq = if tot > 0.0 { tau_y * share[i] / tot } else { 0.0 };
            self.ankle_off[i] = self.torque_to_angle(sides_p[i], tq);
        }
        self.ankle_offset = self.torque_to_angle("foot.L_pitch", tau_y / grounded_c.len() as f64);
        self.quiet = if (self.ankle_offset - self.off_prev).abs() < 0.02_f64.to_radians() {
            self.quiet + dt
        } else {
            0.0
        };
        let v = (self.com_v[0] * self.com_v[0] + self.com_v[1] * self.com_v[1]).sqrt();
        if v > self.cfg.lock_release_v {
            self.still = 0.0;
        } else if v < self.cfg.lock_still_v.unwrap_or(1e9) {
            self.still += dt;
        }
        if let Some(lrd) = self.cfg.lock_release_d {
            let dd = ((self.dist[0] - self.dist_ref[0]).powi(2) + (self.dist[1] - self.dist_ref[1]).powi(2)).sqrt();
            if self.still == 0.0 || dd > lrd {
                self.still = 0.0;
                self.dist_ref = self.dist;
            }
        }
        self.off_prev = self.ankle_offset;

        let excess = p[1] - p[1].abs().min(self.cfg.cop_hip).copysign(p[1]);
        self.hip_i = (self.hip_i + (-self.cfg.hip_rate * excess - self.cfg.hip_leak * self.hip_i) * dt)
            .clamp(-self.cfg.hip_max, self.cfg.hip_max);
        let want_h = (-self.cfg.hip_gain * excess + self.hip_i).clamp(-self.cfg.hip_max, self.cfg.hip_max);
        self.hip_lean += (want_h - self.hip_lean).clamp(-self.cfg.hip_slew * dt, self.cfg.hip_slew * dt);

        let sides_r = ["foot.L_roll", "foot.R_roll"];
        for i in 0..2 {
            if single && s[i].1 && self.cfg.ss_ankle_torque {
                let dx = ((ref_[0] + p[0]) - self.md.xpos(self.feet[i])[0])
                    .clamp(-self.cfg.cop_limit_x, self.cfg.cop_limit_x);
                self.ankle_roll[i] = Some(self.torque_to_angle(sides_r[i], mass * 9.81 * dx));
            } else {
                self.ankle_roll[i] = None;
            }
        }

        if single {
            if !self.single_prev {
                self.shift_hold = self.hip_shift;
                self.ss_i = 0.0;
                self.swing_free = false;
                self.swing_roll_f = None;
            }
            let lx = if self.cfg.lean_lateral { lean[0] } else { 0.0 };
            let ex = com_f[0] + lx;
            let vx = self.com_v[0];
            self.ss_i = (self.ss_i + self.cfg.ss_ki * ex * dt).clamp(-self.cfg.roll_max, self.cfg.roll_max);
            self.hip_shift = (self.shift_hold - self.cfg.ss_kp * (ex + vx / omega) - self.ss_i)
                .clamp(-self.cfg.roll_max, self.cfg.roll_max);
            for i in 0..2 {
                let cur = self.hip_roll_cmd[i];
                if s[i].1 {
                    self.hip_roll_cmd[i] = cur
                        + (self.hip_shift - cur).clamp(-self.cfg.ss_slew * dt, self.cfg.ss_slew * dt);
                } else {
                    if loads[i] < self.cfg.ground_load * mass * 9.81 {
                        self.swing_free = true;
                    }
                    let want = if self.swing_land || self.swing_parallel {
                        let b = if self.cfg.swing_ik {
                            dt / (self.cfg.swing_roll_tau + dt)
                        } else {
                            1.0
                        };
                        let f0 = self.swing_roll_f.unwrap_or(cur);
                        let f1 = f0 + b * (self.hip_shift - f0);
                        self.swing_roll_f = Some(f1);
                        f1
                    } else if self.swing_free {
                        self.cfg.swing_clear
                    } else {
                        self.shift_hold
                    };
                    self.hip_roll_cmd[i] = cur
                        + (want - cur).clamp(-self.cfg.roll_slew * dt, self.cfg.roll_slew * dt);
                }
            }
        } else {
            let mut ff = 0.0;
            if self.cfg.lat_ff {
                let mid_x = 0.5 * (s[0].0[0] + s[1].0[0]);
                ff = (ref_[0] - mid_x) / self.leg;
            }
            let lx = if self.cfg.lean_lateral { lean[0] } else { 0.0 };
            ff -= lx / self.leg;
            if self.single_prev {
                self.roll_i = ff - self.hip_shift - self.cfg.roll_kp * (com_f[0] + lx);
            }
            self.roll_i = (self.roll_i + self.cfg.roll_ki * (com_f[0] + lx) * dt)
                .clamp(-self.cfg.roll_max, self.cfg.roll_max);
            let want = (ff - (self.cfg.roll_kp * (com_f[0] + lx) + self.cfg.roll_kd * self.com_v[0] + self.roll_i))
                .clamp(-self.cfg.roll_max, self.cfg.roll_max);
            self.hip_shift += (want - self.hip_shift).clamp(-self.cfg.roll_slew * dt, self.cfg.roll_slew * dt);
            for i in 0..2 {
                let cur = self.hip_roll_cmd[i];
                self.hip_roll_cmd[i] = cur
                    + (self.hip_shift - cur).clamp(-self.cfg.ss_slew * dt, self.cfg.ss_slew * dt);
            }
        }
        self.single_prev = single;
    }

    pub fn control(&mut self) {
        let dt = self.md.timestep();
        self.soles(true);
        self.balance_loop();

        let mut eqf: HashMap<i32, f64> = HashMap::new();
        let cnstr_eq = self.md.cnstr_equality();
        {
            let et = self.md.efc_type();
            let ei = self.md.efc_id();
            let ef = self.md.efc_force();
            for ((&t, &id), &f) in et.iter().zip(ei.iter()).zip(ef.iter()) {
                if t == cnstr_eq {
                    *eqf.entry(id).or_insert(0.0) += f;
                }
            }
        }

        let nw = self.w.len();
        for idx in 0..nw {
            let (q_adr, dq_adr, gq_adr, gdof_adr, dq_drum, ddof_drum, eq_stick, eq_lock, act, lo, hi, p) = {
                let w = &self.w[idx];
                (w.q, w.dq, w.gq, w.gdof, w.dq_, w.ddof, w.eq_stick, w.eq_lock, w.act, w.lo, w.hi, w.p.clone())
            };
            let q = self.md.qpos()[q_adr];
            let _dq = self.md.qvel()[dq_adr];
            let phi = self.md.qpos()[gq_adr];
            let dphi = self.md.qvel()[gdof_adr];

            if self.md.eq_active(eq_stick) {
                if eqf.get(&eq_stick).copied().unwrap_or(0.0).abs() > p.t_clutch {
                    self.md.set_eq_active(eq_stick, false);
                    self.w[idx].slipping = true;
                }
            } else if (dphi - self.md.qvel()[ddof_drum]).abs() < 0.2 {
                let d_q = self.md.qpos()[dq_drum];
                self.md.set_eq_data0(eq_stick, phi - d_q);
                self.md.set_eq_active(eq_stick, true);
                self.w[idx].slipping = false;
            }

            let mut tgt = self.target[idx];
            let bone = self.w[idx].bone.as_str();
            let axis = self.w[idx].axis.as_str();
            let side = self.w[idx].side;
            let mut torque_mode = false;
            if bone == "foot"
                && self.balance
                && self.swing != side
                && (axis == "pitch" || side.and_then(|s| self.ankle_roll[s]).is_some())
            {
                torque_mode = true;
                let s = side.unwrap();
                if axis == "pitch" {
                    tgt += self.ankle_off[s] + self.lean_q;
                } else {
                    tgt += self.ankle_roll[s].unwrap() - self.hip_roll_cmd[s];
                }
            } else if bone == "foot" && axis == "roll" {
                tgt -= self.hip_roll_cmd[side.unwrap()];
            } else if bone == "shank" && side.and_then(|s| self.knee_tau[s]).is_some() {
                torque_mode = true;
                let kt = self.knee_tau[side.unwrap()].unwrap();
                let wname = self.w[idx].name.clone();
                tgt += self.torque_to_angle(&wname, kt);
            } else if bone == "thigh" && axis == "pitch" {
                tgt += self.hip_lean;
            } else if bone == "thigh" && axis == "roll" {
                tgt += self.hip_roll_cmd[side.unwrap()];
            }
            tgt = tgt.clamp(lo, hi);
            self.applied[idx] = tgt;

            let err = tgt - q;
            let g = if torque_mode {
                0.0
            } else if self.w[idx].bone == "foot" {
                self.cfg.outer_gain_foot
            } else {
                1.0
            };
            self.w[idx].trim = (self.w[idx].trim + g * self.cfg.ki * err * dt)
                .clamp(-self.cfg.trim_max, self.cfg.trim_max);
            let ratio = p.tackle * p.r_p / p.r_d;
            let phi_des = ratio * (tgt + g * self.cfg.kq * err + self.w[idx].trim);
            let gerr = phi_des - phi;
            let mut ctrl = p.kg_scale * (self.cfg.kg * gerr - self.cfg.kdg * dphi);

            let was = self.w[idx].locked;
            let tol = self.cfg.lock_tol * if self.w[idx].bone == "foot" { self.cfg.lock_tol_scale_foot } else { 1.0 };
            let still_ok = match self.cfg.lock_still {
                None => true,
                Some(ls) => self.still > ls,
            };
            let locked = self.lock_enabled
                && p.t_hold > 0.0
                && still_ok
                && dphi.abs() < self.cfg.lock_rate
                && err.abs() < 3.0 * self.cfg.lock_tol
                && (!torque_mode || self.quiet > self.cfg.ankle_quiet)
                && gerr.abs() < tol * ratio * if was { 2.0 } else { 1.0 };

            if locked {
                ctrl = 0.0;
                self.md.set_dof_frictionloss(gdof_adr, p.t_hold);
                if !was {
                    self.md.set_eq_data0(eq_lock, phi);
                    self.md.set_eq_active(eq_lock, true);
                } else if eqf.get(&eq_lock).copied().unwrap_or(0.0).abs() > p.t_hold {
                    self.md.set_eq_active(eq_lock, false);
                    self.w[idx].backdriven += 1;
                } else if !self.md.eq_active(eq_lock) && dphi.abs() < 0.05 {
                    self.md.set_eq_data0(eq_lock, phi);
                    self.md.set_eq_active(eq_lock, true);
                }
            } else {
                self.md.set_eq_active(eq_lock, false);
                self.md.set_dof_frictionloss(gdof_adr, self.cfg.gear_friction * p.t_stall);
            }

            let wn = dphi / p.w_noload;
            let lim = self.cfg.current_limit * p.t_clutch / p.t_stall;
            ctrl = ctrl.clamp(wn - lim, wn + lim).clamp(-1.0, 1.0);
            self.md.ctrl_mut()[act as usize] = ctrl;
            self.w[idx].locked = locked;
        }
    }

    pub fn step(&mut self) {
        self.control();
        self.md.step();
        self.readout();
        if self.fell_phase.is_none() && self.md.xmat(self.pelvis)[8] < 0.94 {
            let ph = self.phase.split(' ').next().unwrap_or("-").to_string();
            self.fell_phase = Some(ph);
        }
        if self.trace.is_some() {
            use std::io::Write;
            let t = self.md.time();
            let e = self.total_energy();
            let (_, loads) = self.cop();
            let qp = self.md.qpos().to_vec();
            if let Some(ref mut f) = self.trace {
                let _ = write!(f, "{t:.6},{e:.12},{:.12},{:.12}", loads[0], loads[1]);
                for q in qp {
                    let _ = write!(f, ",{q:.12}");
                }
                let _ = writeln!(f);
            }
        }
    }

    pub fn readout(&mut self) {
        self.steps += 1;
        let dt = self.md.timestep();
        for idx in 0..self.w.len() {
            let (t_a, t_b, act, gdof, ddof, slipping, locked, p) = {
                let w = &self.w[idx];
                (w.t_a, w.t_b, w.act, w.gdof, w.ddof, w.slipping, w.locked, w.p.clone())
            };
            let f_a = self.line_force(t_a);
            let f_b = self.line_force(t_b);
            let tq = self.md.actuator_force(act);
            let ctrl = self.md.ctrl()[act as usize];
            let current = p.i_stall * tq / p.t_stall;
            let pw = if p.bldc {
                0.75 * current * current * p.r_ohm + (tq * self.md.qvel()[gdof]).max(0.0) / p.eta
            } else {
                (ctrl * p.volt * current).abs()
            };
            let s = &mut self.w[idx].stats;
            s.f_a = s.f_a.max(f_a);
            s.f_b = s.f_b.max(f_b);
            if f_a <= 0.0 {
                s.slack_a += 1;
            }
            if f_b <= 0.0 {
                s.slack_b += 1;
            }
            if slipping {
                s.slip += (self.md.qvel()[gdof] - self.md.qvel()[ddof]).abs() * dt;
            }
            s.tq = s.tq.max(tq.abs());
            if tq.abs() > p.cont_fraction * p.t_stall {
                s.over += 1;
            }
            s.e_j += pw * dt;
            if locked {
                s.locked += 1;
            }
            s.hot = if f_a.max(f_b) > p.f_cont { s.hot + dt } else { 0.0 };
            s.hot_max = s.hot_max.max(s.hot);
            s.n += 1;
        }
    }

    pub fn run(&mut self, seconds: f64) {
        let n = (seconds / self.md.timestep()).round() as usize;
        for _ in 0..n {
            self.step();
        }
    }

    pub fn pelvis_state(&self) -> (f64, f64) {
        let z = self.md.xpos(self.pelvis)[2];
        let xm = self.md.xmat(self.pelvis);
        let tilt = xm[8].clamp(-1.0, 1.0).acos().to_degrees();
        (z, tilt)
    }

    pub fn standing(&self) -> bool {
        let (z, tilt) = self.pelvis_state();
        z > 0.80 && tilt < 20.0
    }

    pub fn total_energy(&self) -> f64 {
        self.w.iter().map(|w| w.stats.e_j).sum()
    }

    pub fn move_to(&mut self, targets: &[(usize, f64)], seconds: f64) {
        let start: Vec<f64> = targets.iter().map(|&(i, _)| self.target[i]).collect();
        let n = (seconds / self.md.timestep()).round() as usize;
        for step_i in 1..=n {
            let f = step_i as f64 / n as f64;
            for (&(idx, v), &s0) in targets.iter().zip(start.iter()) {
                self.target[idx] = s0 + (v - s0) * f;
            }
            self.step();
        }
    }

    pub fn push(&mut self, body: &str, force_xyz: [f64; 3], seconds: f64) {
        let bid = self.md.name2id(OBJ_BODY, body);
        let n = (seconds / self.md.timestep()).round() as usize;
        for _ in 0..n {
            self.md.set_xfrc(bid, force_xyz);
            self.step();
        }
        self.md.set_xfrc(bid, [0.0, 0.0, 0.0]);
    }
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm3(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
