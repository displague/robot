use std::collections::HashMap;

use crate::mj::{MjData, OBJ_JOINT};
use crate::rig::Rig;

pub fn stand(r: &mut Rig) {
    r.run(4.0);
}

pub fn push(r: &mut Rig, f: f64) {
    r.run(1.5);
    r.push("spine", [0.0, -f, 0.0], 0.2);
    r.run(3.0);
}

pub fn shift(r: &mut Rig, hold: f64) {
    r.run(1.5);
    if !r.cfg.balance_locks {
        r.lock_enabled = false;
    }
    let n = (3.0 / r.md.timestep()).round() as usize;
    for i in 0..n {
        let frac = (i + 1) as f64 / n as f64;
        r.weight = [0.5 + 0.5 * frac, 0.5 - 0.5 * frac];
        r.step();
    }
    r.run(hold);
}

pub fn onefoot(r: &mut Rig) {
    shift(r, 2.0);
    if !r.cfg.balance_locks {
        r.lock_enabled = false;
    }
    for _ in 0..6000 {
        let (_, loads) = r.cop();
        let (e, _, _) = r.support();
        if loads[1] < 0.1 * r.mass * 9.81 && e[0].abs() < 0.01 {
            break;
        }
        r.step();
    }
    r.swing = Some(1);
    let hip = 10.0_f64.to_radians();
    let knee = 50.0_f64.to_radians();
    let foot = r.cfg.stand_lean - (knee - hip);
    let t = vec![
        (r.by_name["thigh.R_pitch"], -hip),
        (r.by_name["shank.R_pitch"], knee),
        (r.by_name["foot.R_pitch"], foot),
    ];
    r.move_to(&t, 1.0);
    r.run(10.0);
}

fn unloaded(r: &mut Rig, i: usize, timed_out: &mut bool) {
    let n = (10.0 / r.md.timestep()).round() as usize;
    for _ in 0..n {
        let (_, loads) = r.cop();
        let (e, _, _) = r.support();
        let rm = r.md.xmat(r.pelvis);
        let roll = rm[6].atan2(rm[0]).to_degrees();
        if loads[i] < 0.1 * r.mass * 9.81
            && (e[0] + r.lean_xy[0]).abs() < 0.01
            && r.com_v[0].abs() < 0.02
            && roll.abs() < 1.5
        {
            return;
        }
        r.step();
    }
    *timed_out = true;
}

pub struct StepResult {
    pub standing: bool,
    pub fell_phase: Option<String>,
    pub timed_out: bool,
    pub errors_mm: Vec<i32>,
    pub energy_j: f64,
    pub time_s: f64,
}

struct StepCtx {
    lt: f64,
    ls: f64,
    big: f64,
    stand_lean: f64,
    sole: f64,
    k0: f64,
    beta0: f64,
    theta0: f64,
    j_th: [i32; 2],
    j_ft: [i32; 2],
    y_l0: f64,
    crouched: bool,
    sink_carry: f64,
    s_pos: [f64; 2],
    timed_out: bool,
    errors_mm: Vec<i32>,
    ik_d: *mut MjData,
    swing_q: HashMap<usize, f64>,
    body_f: Option<Vec<f64>>,
    aim: [f64; 2],
    x0: [f64; 2],
    att0: [[f64; 2]; 2],
    restore: Vec<(usize, f64)>,
}

impl StepCtx {
    fn leg(&self, d: f64, h: f64) -> (f64, f64, f64) {
        let r2 = d * d + h * h;
        let k = ((r2 - self.lt * self.lt - self.ls * self.ls) / (2.0 * self.lt * self.ls))
            .clamp(-1.0, 1.0)
            .acos();
        let theta = d.atan2(h);
        let beta = (self.ls * k.sin() / r2.sqrt()).asin();
        let q_t = (theta - beta) - (self.theta0 - self.beta0);
        let q_k = (k - self.k0).max(0.0);
        (q_t, q_k, self.stand_lean - q_k - q_t)
    }

    fn measure(&mut self, r: &Rig) {
        for i in 0..2 {
            self.s_pos[i] = self.y_l0 - r.md.xanchor(self.j_ft[i])[1];
        }
    }

    fn com_ahead(&self, r: &Rig) -> f64 {
        self.y_l0 - r.md.subtree_com(r.pelvis)[1]
    }

    fn hip_offsets(&self, r: &Rig) -> [f64; 2] {
        let c = self.com_ahead(r);
        [
            self.y_l0 - r.md.xanchor(self.j_th[0])[1] - c,
            self.y_l0 - r.md.xanchor(self.j_th[1])[1] - c,
        ]
    }

    fn bias(&self, f: f64, w: &[f64; 2]) -> [f64; 2] {
        [
            0.0,
            -(f - (w[0] * (self.s_pos[0] + self.sole) + w[1] * (self.s_pos[1] + self.sole))),
        ]
    }

    fn planned_legs(
        &self,
        r: &Rig,
        f: f64,
        crouch: f64,
        reach: [f64; 2],
        off: &[f64; 2],
        grounded_mask: [bool; 2],
    ) -> Vec<(usize, f64)> {
        let d = [f + off[0] - self.s_pos[0], f + off[1] - self.s_pos[1]];
        let mut h = f64::INFINITY;
        for i in 0..2 {
            if grounded_mask[i] {
                h = h.min((self.big * self.big - d[i] * d[i]).max(0.0).sqrt());
            }
        }
        h -= crouch;
        let mut out = Vec::with_capacity(6);
        let sides = ["L", "R"];
        for i in 0..2 {
            let (t, k, a) = self.leg(d[i], h + reach[i]);
            out.push((r.by_name[&format!("thigh.{}_pitch", sides[i])], t));
            out.push((r.by_name[&format!("shank.{}_pitch", sides[i])], k));
            out.push((r.by_name[&format!("foot.{}_pitch", sides[i])], a));
        }
        out
    }

    fn slew(&self, r: &mut Rig, plan: &[(usize, f64)], dt: f64) {
        let lim = r.cfg.plan_slew * dt;
        for &(idx, v) in plan {
            r.target[idx] += (v - r.target[idx]).clamp(-lim, lim);
        }
    }

    fn restore_rolls(&self, r: &mut Rig, side: usize, dt: f64) {
        if r.cop().1[side] > 0.3 * r.mass * 9.81 {
            let lim = r.cfg.roll_restore * dt;
            for &(idx, v) in &self.restore {
                r.target[idx] += (v - r.target[idx]).clamp(-lim, lim);
            }
        }
    }

    fn set_weight(&self, r: &mut Rig, w: [f64; 2]) {
        if r.cfg.tp_shift_ff && !r.cfg.lat_ff {
            let s = r.soles(false);
            let dx = (w[0] - r.weight[0]) * s[0].0[0] + (w[1] - r.weight[1]) * s[1].0[0];
            r.roll_i -= dx / self.big;
        }
        r.weight = w;
    }

    fn sole_att_of(&self, r: &Rig, d: *mut MjData, side: usize) -> [f64; 2] {
        let rm = r.md.xmat_of(d, r.feet[side]);
        [rm[7].atan2(rm[4]), (-rm[6]).atan2(rm[8])]
    }

    fn ik_solve(
        &self,
        r: &Rig,
        side: usize,
        x: f64,
        y: f64,
        z: f64,
        att: [f64; 2],
        bf: &[f64],
    ) -> Vec<(usize, f64)> {
        let sname = if side == 0 { "L" } else { "R" };
        let all_names = [
            format!("thigh.{sname}_roll"),
            format!("thigh.{sname}_pitch"),
            format!("shank.{sname}_pitch"),
            format!("foot.{sname}_pitch"),
            format!("foot.{sname}_roll"),
        ];
        let names = if r.cfg.ik_lateral { &all_names[..] } else { &all_names[1..4] };
        let widxs: Vec<usize> = names.iter().map(|n| r.by_name[n]).collect();
        let qadrs: Vec<usize> = widxs.iter().map(|&wi| r.w[wi].q).collect();
        let aj = self.j_ft[side];
        let nq = names.len();
        r.md.qpos_of_mut(self.ik_d).copy_from_slice(bf);
        let mut q: Vec<f64> = widxs
            .iter()
            .enumerate()
            .map(|(k, &wi)| *self.swing_q.get(&wi).unwrap_or(&r.md.qpos()[qadrs[k]]))
            .collect();
        let lo: Vec<f64> = widxs.iter().map(|&wi| r.w[wi].lo).collect();
        let hi: Vec<f64> = widxs.iter().map(|&wi| r.w[wi].hi).collect();

        let eval_resid = |qq: &[f64]| -> Vec<f64> {
            {
                let qp = r.md.qpos_of_mut(self.ik_d);
                for (a, &v) in qadrs.iter().zip(qq.iter()) {
                    qp[*a] = v;
                }
            }
            r.md.kinematics(self.ik_d);
            let pr = self.sole_att_of(r, self.ik_d, side);
            let xa = r.md.xanchor_of(self.ik_d, aj);
            if r.cfg.ik_lateral {
                vec![xa[0] - x, xa[1] - y, xa[2] - z, pr[0] - att[0], pr[1] - att[1]]
            } else {
                vec![xa[1] - y, xa[2] - z, pr[0] - att[0]]
            }
        };

        for _ in 0..3 {
            let e = eval_resid(&q);
            let mut jmat = vec![0.0; nq * nq];
            let mut q2 = q.clone();
            for j in 0..nq {
                q2[j] += 1e-4;
                let ep = eval_resid(&q2);
                q2[j] = q[j];
                for i in 0..nq {
                    jmat[i * nq + j] = (ep[i] - e[i]) / 1e-4;
                }
            }
            let mut amat = vec![0.0; nq * nq];
            for i in 0..nq {
                for k in 0..nq {
                    let mut s = if i == k { r.cfg.ik_damp * r.cfg.ik_damp } else { 0.0 };
                    for j in 0..nq {
                        s += jmat[i * nq + j] * jmat[k * nq + j];
                    }
                    amat[i * nq + k] = s;
                }
            }
            let sol = solve_linear(&mut amat, &e, nq);
            let mut dq = vec![0.0; nq];
            let mut max_abs = 1e-9_f64;
            for j in 0..nq {
                let mut s = 0.0;
                for i in 0..nq {
                    s += jmat[i * nq + j] * sol[i];
                }
                dq[j] = s;
                max_abs = max_abs.max(s.abs());
            }
            let scale = (r.cfg.ik_step / max_abs).min(1.0);
            for j in 0..nq {
                q[j] = (q[j] - dq[j] * scale).clamp(lo[j], hi[j]);
            }
        }
        widxs.into_iter().zip(q.into_iter()).collect()
    }

    fn swing_ik(
        &mut self,
        r: &mut Rig,
        side: usize,
        path: &dyn Fn(f64) -> (f64, f64),
        seconds: f64,
        until: Option<&dyn Fn(&Rig) -> bool>,
    ) -> bool {
        let dt = r.md.timestep();
        let n = (seconds / dt).round() as usize;
        let a = dt / r.cfg.swing_ik_tau.max(dt);
        if self.body_f.is_none() || self.swing_q.is_empty() {
            self.body_f = Some(r.md.qpos().to_vec());
            self.aim = [0.0, 0.0];
        }
        let aj = self.j_ft[side];
        let sname = if side == 0 { "L" } else { "R" };
        let w_hip_p = r.by_name[&format!("thigh.{sname}_pitch")];
        let w_hip_r = r.by_name[&format!("thigh.{sname}_roll")];
        let w_ft_r = r.by_name[&format!("foot.{sname}_roll")];

        for i in 1..=n {
            let mut g = i as f64 / n as f64;
            g = g * g * (3.0 - 2.0 * g);
            {
                let bf = self.body_f.as_mut().unwrap();
                let qp = r.md.qpos();
                for k in 0..bf.len() {
                    bf[k] += a * (qp[k] - bf[k]);
                }
                let qnorm = (bf[3] * bf[3] + bf[4] * bf[4] + bf[5] * bf[5] + bf[6] * bf[6]).sqrt();
                for k in 3..7 {
                    bf[k] /= qnorm;
                }
            }
            let (y, z) = path(g);
            let xa = r.md.xanchor(aj);
            let err = [y - xa[1], z - xa[2]];
            self.aim[0] = (self.aim[0] + r.cfg.swing_ki * err[0] * dt).clamp(-r.cfg.swing_cmax, r.cfg.swing_cmax);
            self.aim[1] = (self.aim[1] + r.cfg.swing_ki * err[1] * dt).clamp(-r.cfg.swing_cmax, r.cfg.swing_cmax);
            let sol = {
                let bf = self.body_f.as_ref().unwrap();
                self.ik_solve(
                    r,
                    side,
                    self.x0[side],
                    y + self.aim[0],
                    z + self.aim[1],
                    self.att0[side],
                    bf,
                )
            };
            for (wi, v) in sol {
                self.swing_q.insert(wi, v);
                let off = if wi == w_hip_p {
                    r.hip_lean
                } else if wi == w_hip_r {
                    r.hip_roll_cmd[side]
                } else if wi == w_ft_r {
                    -r.hip_roll_cmd[side]
                } else {
                    0.0
                };
                r.target[wi] = v - off;
            }
            r.step();
            if let Some(u) = until {
                if u(r) {
                    return true;
                }
            }
        }
        false
    }

    fn place(&mut self, r: &mut Rig, swing: usize, s_new: f64, tag: &str) {
        let stance = 1 - swing;
        self.measure(r);
        let f = self.com_ahead(r);
        r.swing = Some(swing);
        r.swing_land = false;
        let sname = if swing == 0 { "L" } else { "R" };
        let st_name = if stance == 0 { "L" } else { "R" };
        r.phase = format!("{tag} lift {sname}");

        self.swing_q.clear();
        self.restore.clear();
        let keep = r.cfg.transfer_plan && r.cfg.tp_keep_crouch && self.crouched;
        if r.cfg.ik_lateral {
            let hr = r.by_name[&format!("thigh.{sname}_roll")];
            let fr = r.by_name[&format!("foot.{sname}_roll")];
            self.restore.push((hr, r.target[hr]));
            self.restore.push((fr, r.target[fr]));
        }
        if keep {
            r.run(0.3);
        } else {
            let d_st = f + self.hip_offsets(r)[stance] - self.s_pos[stance];
            let h_st = (self.big * self.big - d_st * d_st).max(0.0).sqrt();
            let (t, k, a) = self.leg(d_st, h_st);
            let tgt = vec![
                (r.by_name[&format!("thigh.{st_name}_pitch")], t),
                (r.by_name[&format!("shank.{st_name}_pitch")], k),
                (r.by_name[&format!("foot.{st_name}_pitch")], a),
            ];
            r.move_to(&tgt, 0.3);
        }
        let a0 = r.md.xanchor(self.j_ft[swing]);
        self.x0[swing] = a0[0];
        self.att0[swing] = self.sole_att_of(r, r.md.d, swing);
        let z_f = r.md.xanchor(self.j_ft[stance])[2];
        let hover_h = r.cfg.hover_h;
        self.swing_ik(r, swing, &|g| (a0[1], a0[2] + (z_f + hover_h - a0[2]) * g), 1.2, None);
        self.swing_ik(r, swing, &|_| (a0[1], z_f + hover_h), 0.5, None);

        r.swing_land = true;
        r.phase = format!("{tag} place {sname}");
        let a0 = r.md.xanchor(self.j_ft[swing]);
        let y_m = self.y_l0 - s_new;
        let z_f = r.md.xanchor(self.j_ft[stance])[2];
        let hover_t = r.cfg.hover_t;
        let place_t = r.cfg.place_t;
        let land_reach = r.cfg.land_reach;
        self.swing_ik(r, swing, &|g| (a0[1] + (y_m - a0[1]) * g, a0[2] + (z_f + hover_h - a0[2]) * g), hover_t, None);
        self.swing_ik(r, swing, &|_| (y_m, z_f + hover_h), 0.3, None);
        let touch = |rr: &Rig| -> bool { rr.cop().1[swing] > rr.cfg.land_load * rr.mass * 9.81 };
        self.swing_ik(
            r,
            swing,
            &|g| (y_m, z_f + hover_h - (hover_h + land_reach) * g),
            place_t,
            Some(&touch),
        );
        r.swing = None;
        r.swing_land = false;
        self.measure(r);
        let actual_mm = (1e3 * (self.s_pos[swing] - self.s_pos[1 - swing])).round() as i32;
        let planned_mm = (1e3 * (s_new - self.s_pos[1 - swing])).round() as i32;
        self.errors_mm.push(actual_mm - planned_mm);
        println!("   {sname} foot placed at t={:.2} s, {actual_mm} mm ahead of the other (planned {planned_mm})", r.md.time());
    }

    fn transfer_plan(&mut self, r: &mut Rig, f1: f64, to: usize, crouch: Option<f64>) {
        let dt = r.md.timestep();
        let frm = 1 - to;
        let cr = crouch.unwrap_or(r.cfg.tp_crouch);
        let c0 = (if self.crouched { cr } else { 0.0 }) + self.sink_carry;
        self.sink_carry = 0.0;
        self.measure(r);
        let mut f0 = self.com_ahead(r);
        let off = self.hip_offsets(r);
        let mut w0 = r.weight;
        r.knee_tau = [None, None];
        let mut reach0 = r.cfg.tp_start_reach.unwrap_or(r.cfg.land_reach);

        if r.cfg.tp_settle_load {
            let t0 = r.md.time();
            let mut still = 0.0;
            let mut press = 0.0;
            let mut lo = 0.0;
            if r.cfg.tp_press_from_landed {
                let d = [f0 + off[0] - self.s_pos[0], f0 + off[1] - self.s_pos[1]];
                let h = (self.big * self.big - d[0] * d[0]).max(0.0).sqrt()
                    .min((self.big * self.big - d[1] * d[1]).max(0.0).sqrt())
                    - c0;
                let h_to = r.md.xanchor(self.j_th[to])[2] - r.md.xanchor(self.j_ft[to])[2];
                let alpha = (r.lean_xy[0].abs() / 0.002).min(1.0);
                lo = (h_to - h).clamp(-0.05, r.cfg.reach_0 * alpha);
                press = lo;
            }
            let target = r.cfg.land_load * r.mass * 9.81;
            loop {
                let load = r.cop().1[to];
                let rate = if r.cfg.tp_press_from_landed && press < 0.0 {
                    r.cfg.tp_press_catchup
                } else {
                    r.cfg.tp_press_rate
                };
                let err = (target - load) / target;
                let alpha = (r.lean_xy[0].abs() / 0.002).min(1.0);
                let step_ = err.clamp(0.0, 1.0) * alpha + err.clamp(-1.0, 1.0) * (1.0 - alpha);
                press = (press + rate * dt * step_).clamp(lo, r.cfg.land_reach);
                let mut reach = [r.cfg.reach_0; 2];
                reach[to] = press;
                let plan = self.planned_legs(r, f0, c0, reach, &off, [true, true]);
                self.slew(r, &plan, dt);
                self.restore_rolls(r, to, dt);
                r.step();
                let vnorm = (r.com_v[0] * r.com_v[0] + r.com_v[1] * r.com_v[1]).sqrt();
                still = if load > target && vnorm < 0.02 { still + dt } else { 0.0 };
                if still > 0.3 || r.md.time() - t0 > 3.0 {
                    break;
                }
            }
            self.measure(r);
            f0 = self.com_ahead(r);
            w0 = r.weight;
            reach0 = press;
        }

        let n_a = (r.cfg.tp_a / dt).round() as usize;
        let n_hold = (r.cfg.tp_hold / dt).round() as usize;
        for i in 1..=(n_a + n_hold) {
            let mut g = (i as f64 / n_a as f64).min(1.0);
            g = g * g * (3.0 - 2.0 * g);
            let f = f0 + (f1 - f0) * g;
            let w = [w0[0] + (0.5 - w0[0]) * g, w0[1] + (0.5 - w0[1]) * g];
            self.set_weight(r, w);
            r.com_bias = self.bias(f, &r.weight);
            let mut reach = [r.cfg.reach_0; 2];
            reach[to] = reach0 + (r.cfg.reach_0 - reach0) * g;
            let plan = self.planned_legs(r, f, c0 + (cr - c0) * g, reach, &off, [true, true]);
            self.slew(r, &plan, dt);
            self.restore_rolls(r, to, dt);
            r.step();
        }

        let n_b = (r.cfg.tp_b / dt).round() as usize;
        let mut released = false;
        let mut t_rel = 0.0;
        let mut i = 0usize;
        let mut w_to = [0.0, 0.0];
        w_to[to] = 1.0;
        loop {
            i += 1;
            let g = (i as f64 / n_b as f64).min(1.0);
            let w = [0.5 + (w_to[0] - 0.5) * g, 0.5 + (w_to[1] - 0.5) * g];
            self.set_weight(r, w);
            r.com_bias = self.bias(f1, &r.weight);
            let arrived = ((r.com_share[to] - 0.6) / 0.3).clamp(0.0, 1.0);
            let load = r.cop().1[frm];
            if !released
                && g >= 1.0
                && load < 0.1 * r.mass * 9.81
                && (r.com_f.unwrap()[0] + r.lean_xy[0]).abs() < 0.01
                && r.com_v[0].abs() < 0.02
            {
                released = true;
                t_rel = r.md.time();
                r.swing = Some(frm);
            }
            let straight = if released {
                if r.cfg.tp_keep_crouch {
                    0.0
                } else {
                    ((r.md.time() - t_rel) / 1.5).min(1.0)
                }
            } else {
                0.0
            };
            let mut reach = [r.cfg.reach_0; 2];
            reach[frm] = r.cfg.reach_0 - (r.cfg.reach_0 + r.cfg.trail_lift) * if released { 1.0 } else { arrived };
            let mut gm = [true, true];
            if released {
                gm[frm] = false;
            }
            let plan = self.planned_legs(r, f1, cr * (1.0 - straight), reach, &off, gm);
            self.slew(r, &plan, dt);
            self.restore_rolls(r, to, dt);
            r.step();
            if (released && (straight >= 1.0 || (r.cfg.tp_keep_crouch && r.md.time() - t_rel > 1.0)))
                || (i as f64 * dt) > r.cfg.tp_b + 10.0
            {
                break;
            }
        }
        self.crouched = true;
        self.measure(r);
        let (_, loads) = r.cop();
        let (e, _, _) = r.support();
        println!(
            "   transfer done at t={:.2} s: loads {:.0}/{:.0} N, {}, CoM error ({:.0}, {:.0}) mm",
            r.md.time(),
            loads[0],
            loads[1],
            if released { "released" } else { "NOT released" },
            1e3 * e[0],
            1e3 * e[1]
        );
    }

    fn centre_plan(&mut self, r: &mut Rig, f1: f64, landed: usize) {
        let dt = r.md.timestep();
        self.measure(r);
        let f0 = self.com_ahead(r);
        let off = self.hip_offsets(r);
        let w0 = r.weight;
        let press = [r.cfg.reach_0, r.cfg.reach_0];
        let mut r0 = r.cfg.tp_land_reach;
        if r.cfg.tp_press_from_landed {
            let d = [f0 + off[0] - self.s_pos[0], f0 + off[1] - self.s_pos[1]];
            let h = (self.big * self.big - d[0] * d[0]).max(0.0).sqrt()
                .min((self.big * self.big - d[1] * d[1]).max(0.0).sqrt())
                - if r.cfg.tp_keep_crouch { r.cfg.tp_crouch } else { 0.0 };
            let h_l = r.md.xanchor(self.j_th[landed])[2] - r.md.xanchor(self.j_ft[landed])[2];
            r0 = (h_l - h).clamp(-0.05, r.cfg.tp_land_reach);
        }
        let t0 = r.md.time();
        loop {
            let mut g = ((r.md.time() - t0) / 1.0).min(1.0);
            g = g * g * (3.0 - 2.0 * g);
            let mut reach = [r.cfg.reach_0, r.cfg.reach_0];
            reach[landed] = r0 + (r.cfg.reach_0 - r0) * g;
            let cr = r.cfg.tp_crouch * if r.cfg.tp_keep_crouch { 1.0 } else { g };
            let plan = self.planned_legs(r, f0, cr, reach, &off, [true, true]);
            self.slew(r, &plan, dt);
            self.restore_rolls(r, landed, dt);
            r.step();
            let vnorm = (r.com_v[0] * r.com_v[0] + r.com_v[1] * r.com_v[1]).sqrt();
            if g >= 1.0 && ((r.cop().1[landed] > 0.15 * r.mass * 9.81 && vnorm < 0.02) || r.md.time() - t0 > 3.0) {
                break;
            }
        }
        let n_b = (r.cfg.tp_b / dt).round() as usize;
        for i in 1..=n_b {
            let mut g = i as f64 / n_b as f64;
            g = g * g * (3.0 - 2.0 * g);
            let w = [w0[0] + (0.5 - w0[0]) * g, w0[1] + (0.5 - w0[1]) * g];
            self.set_weight(r, w);
            r.com_bias = self.bias(f0, &r.weight);
            let plan = self.planned_legs(r, f0, r.cfg.tp_crouch, press, &off, [true, true]);
            self.slew(r, &plan, dt);
            self.restore_rolls(r, landed, dt);
            r.step();
        }
        let n_a = (r.cfg.tp_a / dt).round() as usize;
        let n_tail = (2.0 / dt).round() as usize;
        for i in 1..=(2 * n_a + n_tail) {
            let mut g = (i as f64 / n_a as f64).min(1.0);
            g = g * g * (3.0 - 2.0 * g);
            let mut g2 = (i as f64 / n_a as f64 - 1.0).clamp(0.0, 1.0);
            g2 = g2 * g2 * (3.0 - 2.0 * g2);
            let f = f0 + (f1 - f0) * g;
            r.com_bias = self.bias(f, &r.weight);
            let plan = self.planned_legs(r, f, r.cfg.tp_crouch * (1.0 - g2), press, &off, [true, true]);
            self.slew(r, &plan, dt);
            self.restore_rolls(r, landed, dt);
            r.step();
        }
    }
}

pub fn take_step(r: &mut Rig, n_steps: usize) -> StepResult {
    let lt = r.thigh_len;
    let ls = r.shank_len;
    let big = r.leg;
    let step_len = r.cfg.step_len;
    let half = 0.5 * step_len;
    let sole = -r.cfg.sole_centre[1];
    let stand_hip = 0.076_f64;

    let k0 = ((big * big - lt * lt - ls * ls) / (2.0 * lt * ls)).clamp(-1.0, 1.0).acos();
    let beta0 = (ls * k0.sin() / big).asin();
    let theta0 = (stand_hip / big).asin();

    let j_th_l = r.md.name2id(OBJ_JOINT, "thigh.L_pitch");
    let j_th_r = r.md.name2id(OBJ_JOINT, "thigh.R_pitch");
    let j_ft_l = r.md.name2id(OBJ_JOINT, "foot.L_pitch");
    let j_ft_r = r.md.name2id(OBJ_JOINT, "foot.R_pitch");
    let y_l0 = r.md.xanchor(j_ft_l)[1];

    let mut ctx = StepCtx {
        lt,
        ls,
        big,
        stand_lean: r.cfg.stand_lean,
        sole,
        k0,
        beta0,
        theta0,
        j_th: [j_th_l, j_th_r],
        j_ft: [j_ft_l, j_ft_r],
        y_l0,
        crouched: false,
        sink_carry: 0.0,
        s_pos: [0.0, 0.0],
        timed_out: false,
        errors_mm: Vec::new(),
        ik_d: r.md.make_scratch_data(),
        swing_q: HashMap::new(),
        body_f: None,
        aim: [0.0, 0.0],
        x0: [0.0, 0.0],
        att0: [[0.0, 0.0]; 2],
        restore: Vec::new(),
    };

    r.swing_parallel = true;
    let lock_was = r.lock_enabled;
    if !r.cfg.step_locks {
        r.lock_enabled = false;
    }
    r.phase = "1 shift onto L".to_string();
    let arm_t = vec![
        (r.by_name["upperarm.L_roll"], -r.cfg.arm_clear),
        (r.by_name["upperarm.R_roll"], r.cfg.arm_clear),
    ];
    r.move_to(&arm_t, 1.0);
    shift(r, 2.0);
    unloaded(r, 1, &mut ctx.timed_out);
    ctx.place(r, 1, step_len, "2/3");

    r.phase = "4 transfer onto R".to_string();
    let walking = n_steps > 1;
    let back = if walking { r.cfg.walk_back } else { r.cfg.transfer_back };
    let crouch = if walking { r.cfg.walk_crouch } else { None };
    ctx.transfer_plan(r, ctx.s_pos[1] + sole - back * half, 1, crouch);
    unloaded(r, 0, &mut ctx.timed_out);
    r.knee_tau[1] = None;
    ctx.measure(r);
    let mut lead = 1usize;

    for k in 2..=n_steps {
        let trail = 1 - lead;
        let s_new = ctx.s_pos[lead] + step_len;
        ctx.place(r, trail, s_new, &format!("w{k}"));
        lead = trail;
        r.phase = format!("w{k} transfer onto {}", if lead == 0 { "L" } else { "R" });
        ctx.transfer_plan(r, ctx.s_pos[lead] + sole - r.cfg.walk_back * half, lead, r.cfg.walk_crouch);
        unloaded(r, 1 - lead, &mut ctx.timed_out);
        r.knee_tau[lead] = None;
        ctx.measure(r);
    }

    let trail = 1 - lead;
    let s_level = ctx.s_pos[lead];
    ctx.place(r, trail, s_level, if n_steps > 1 { "c" } else { "5/6" });
    r.phase = "7 centre".to_string();
    ctx.centre_plan(r, ctx.s_pos[lead] + sole, trail);
    if r.lock_enabled != lock_was {
        r.lock_enabled = lock_was;
        r.run(2.0);
    }

    r.md.delete_scratch_data(ctx.ik_d);

    StepResult {
        standing: r.standing(),
        fell_phase: r.fell_phase.clone(),
        timed_out: ctx.timed_out,
        errors_mm: ctx.errors_mm,
        energy_j: r.total_energy(),
        time_s: r.md.time(),
    }
}

fn solve_linear(a: &mut [f64], b: &[f64], n: usize) -> Vec<f64> {
    let mut rhs = b.to_vec();
    for i in 0..n {
        let mut piv = i;
        let mut best = a[i * n + i].abs();
        for r in (i + 1)..n {
            if a[r * n + i].abs() > best {
                best = a[r * n + i].abs();
                piv = r;
            }
        }
        if piv != i {
            for c in i..n {
                a.swap(i * n + c, piv * n + c);
            }
            rhs.swap(i, piv);
        }
        let d = a[i * n + i];
        if d.abs() < 1e-18 {
            continue;
        }
        for r in (i + 1)..n {
            let f = a[r * n + i] / d;
            for c in i..n {
                a[r * n + c] -= f * a[i * n + c];
            }
            rhs[r] -= f * rhs[i];
        }
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut s = rhs[i];
        for c in (i + 1)..n {
            s -= a[i * n + c] * x[c];
        }
        x[i] = if a[i * n + i].abs() < 1e-18 { 0.0 } else { s / a[i * n + i] };
    }
    x
}
