"""The balance loop and planner on modelled sensors instead of the simulator's truth (docs/26, P-040).

CoM (IMU + joint encoders + the mass model): sampled at RATE, DELAY late, a constant bias (mass model error), a slow
wander (OU, kinematics and posture-dependent mass error) and white noise; linearly interpolated between samples
as an estimator would. Foot load and CoP: 4 corner sensors per sole (docs/07: 4 per foot at the sole corners);
each contact force is split to the corners bilinearly; each corner reads gain * f (gain error per sensor),
hysteresis (reads low by HYST of the load while unloading), drift (+DRIFT per decade of loaded seconds),
saturation SAT per corner, white noise; same RATE and DELAY.

Run:
    python tools/sensor_sweep.py sweep cases=truth,lc_fast,fsr_fast,fsr_bad scenes=push40,stand winds=10:0:head,8:1.5:left
    python tools/sensor_sweep.py one fsr_fast step 0 0 head          # one run, one RESULT line
Cases are CASES below (truth, ideal, only_<error>, delay<ms>, loadcell, fsr, lc_fast, fsr_fast, fsr_bad); JOBS sets
the parallel runs. Each cell: S/F, g if a lift gate timed out, the first fall (phase@time), electrical J."""
import io, contextlib, math, os, subprocess, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mujoco
import sim_tendon as st

CASES = {
    "truth": None,
    # load cells (HX711 + half-bridge per corner): 1 % gain, no hysteresis, 0.5 N noise
    "loadcell": dict(rate=200, delay=0.010, com_bias=0.010, com_wander=0.003, com_noise=0.0005,
                     gain=0.01, hyst=0.0, drift=0.0, sat=400.0, f_noise=0.5,
                     head_gyro_bias=0.01, head_gyro_noise=0.005, head_acc_bias=0.1, head_acc_noise=0.05),
    # FSR 402 behind a load-sharing pad, calibrated: 6 % part-to-part, 10 % hysteresis, 5 %/decade drift,
    # each corner saturating at 80 N of corner load (the pad carries the rest up to the FSR's 20 N)
    "fsr": dict(rate=200, delay=0.010, com_bias=0.010, com_wander=0.003, com_noise=0.0005,
                gain=0.06, hyst=0.10, drift=0.05, sat=80.0, f_noise=1.0,
                head_gyro_bias=0.01, head_gyro_noise=0.005, head_acc_bias=0.1, head_acc_noise=0.05),
    # FSRs, worse: 15 % gain spread (uncalibrated), saturating at 50 N, 20 mm CoM bias, 20 ms delay
    "fsr_bad": dict(rate=100, delay=0.020, com_bias=0.020, com_wander=0.005, com_noise=0.001,
                    gain=0.15, hyst=0.10, drift=0.05, sat=50.0, f_noise=2.0,
                    head_gyro_bias=0.02, head_gyro_noise=0.01, head_acc_bias=0.2, head_acc_noise=0.1),
}
_Z = dict(rate=1000, delay=0.0, com_bias=0.0, com_wander=0.0, com_noise=0.0, gain=0.0, hyst=0.0, drift=0.0,
          sat=1e4, f_noise=0.0, head_gyro_bias=0.0, head_gyro_noise=0.0, head_acc_bias=0.0, head_acc_noise=0.0)
CASES["ideal"] = dict(_Z)
for k, v in dict(rate=200, delay=0.010, com_bias=0.010, com_wander=0.003, com_noise=0.0005, gain=0.06, hyst=0.10,
                 drift=0.05, sat=80.0, f_noise=1.0).items():
    CASES["only_" + k] = _Z | {k: v}
for ms in (2, 5, 10, 20):
    CASES["delay%d" % ms] = _Z | dict(delay=ms / 1000)
# the build's sensors: a 1 kHz ESP32 loop, delay 3 ms (BNO085 fusion and ADC), smooth CoM error, quantised encoders
CASES["lc_fast"] = CASES["loadcell"] | dict(rate=1000, delay=0.003, com_noise=0.0002)
CASES["fsr_fast"] = CASES["fsr"] | dict(rate=1000, delay=0.003, com_noise=0.0002)
SH = st.SOLE_HALF
CORNERS = np.array([(sx * SH[0], sy * SH[1], 0.0) for sx in (-1, 1) for sy in (-1, 1)])


class _Proxy:
    def __init__(self, d, com, pelvis):
        object.__setattr__(self, "_d", d)
        sc = d.subtree_com.copy()
        sc[pelvis] = com
        object.__setattr__(self, "subtree_com", sc)

    def __getattr__(self, k):
        return getattr(self._d, k)


class SensedRig(st.Rig):
    def __init__(self, case, seed=0):
        self.sense = CASES[case]
        self._srng = np.random.default_rng(1000 + seed)
        self._hrng = np.random.default_rng([seed, 54])
        super().__init__()

    def reset(self):
        super().reset()
        if not self.sense:
            return
        c, rng = self.sense, self._srng
        a = rng.uniform(0, 2 * math.pi)
        self._bias = c["com_bias"] * np.array([math.cos(a), math.sin(a), 0.0])
        self._hg_bias = c.get("head_gyro_bias", 0.0) * self._hrng.standard_normal(3)
        self._ha_bias = c.get("head_acc_bias", 0.0) * self._hrng.standard_normal(3)
        self._wander = np.zeros(3)
        self._gain = 1 + c["gain"] * rng.standard_normal((2, 4))
        self._prev_f = np.zeros((2, 4))
        self._loaded_t = np.zeros((2, 4))
        self._buf = []                      # (t, com, corner world positions (2,4,3), corner readings (2,4))
        self._next = 0.0
        self._sample()

    def _corners_true(self):
        m, d = self.model, self.data
        f6 = np.zeros(6)
        out = np.zeros((2, 4))
        pos = np.zeros((2, 4, 3))
        for k, b in enumerate(self.feet):
            R = d.xmat[b].reshape(3, 3)
            c0 = d.xpos[b] + R @ np.array(st.SOLE_CENTRE)
            pos[k] = c0 + CORNERS @ R.T
        for i in range(d.ncon):
            c = d.contact[i]
            if self.floor not in (c.geom1, c.geom2):
                continue
            other = c.geom2 if c.geom1 == self.floor else c.geom1
            for k, b in enumerate(self.feet):
                if m.geom_bodyid[other] != b:
                    continue
                mujoco.mj_contactForce(m, d, i, f6)
                R = d.xmat[b].reshape(3, 3)
                c0 = d.xpos[b] + R @ np.array(st.SOLE_CENTRE)
                p = R.T @ (c.pos - c0)
                u = np.clip((p[0] / SH[0] + 1) / 2, 0, 1)
                v = np.clip((p[1] / SH[1] + 1) / 2, 0, 1)
                w = [(1 - u) * (1 - v), (1 - u) * v, u * (1 - v), u * v]
                out[k] += f6[0] * np.array(w)
        return out, pos

    def _sample(self):
        c, rng, d = self.sense, self._srng, self.data
        dt = 1.0 / c["rate"]
        f, pos = self._corners_true()
        # OU wander of the CoM estimate, tau 1 s
        # smooth wander (posture-dependent mass-model and kinematic error): OU at tau 1 s through a 0.3 s lag
        self._wander += -self._wander * dt + c["com_wander"] * math.sqrt(2 * dt) * rng.standard_normal(3) * [1, 1, 0]
        self._wander_s = getattr(self, "_wander_s", np.zeros(3))
        self._wander_s += (self._wander - self._wander_s) * dt / 0.3
        com = d.subtree_com[self.pelvis] + self._bias + self._wander_s + c["com_noise"] * rng.standard_normal(3) * [1, 1, 0]
        self._loaded_t = np.where(f > 2.0, self._loaded_t + dt, 0.0)
        drift = 1 + c["drift"] * np.log10(1 + self._loaded_t)
        hyst = np.where(f < self._prev_f - 0.5, 1 - c["hyst"], 1.0)
        self._prev_f = f
        r = np.clip(self._gain * drift * hyst * f + c["f_noise"] * rng.standard_normal(f.shape), 0, c["sat"])
        r = np.where(r < 1.0, 0.0, r)
        hq, hg, ha = super().head_imu()
        hg_m = hg + self._hg_bias + c.get("head_gyro_noise", 0.0) * self._hrng.standard_normal(3)
        ha_m = ha + self._ha_bias + c.get("head_acc_noise", 0.0) * self._hrng.standard_normal(3)
        self._buf.append((d.time, com, pos, r, hq, hg_m, ha_m))
        if len(self._buf) > 64:
            self._buf.pop(0)
        self._next = d.time + dt

    def _meas(self):
        """The reading for now: the samples DELAY ago, interpolated (CoM) or held (forces)."""
        t = self.data.time - self.sense["delay"]
        b = self._buf
        j = len(b) - 1
        while j > 0 and b[j][0] > t:
            j -= 1
        if j + 1 < len(b) and b[j + 1][0] > b[j][0]:
            a = min(1.0, max(0.0, (t - b[j][0]) / (b[j + 1][0] - b[j][0])))
            com = (1 - a) * b[j][1] + a * b[j + 1][1]
        else:
            com = b[j][1]
        return com, b[j][2], b[j][3]

    def head_imu(self):
        if not self.sense:
            return super().head_imu()
        t = self.data.time - self.sense["delay"]
        b = self._buf
        j = len(b) - 1
        while j > 0 and b[j][0] > t:
            j -= 1
        if j + 1 < len(b) and b[j + 1][0] > b[j][0]:
            a = min(1.0, max(0.0, (t - b[j][0]) / (b[j + 1][0] - b[j][0])))
            hg = (1 - a) * b[j][5] + a * b[j + 1][5]
            ha = (1 - a) * b[j][6] + a * b[j + 1][6]
        else:
            hg, ha = b[j][5], b[j][6]
        return b[j][4], hg, ha

    def step(self, record=False):
        r = super().step(record)
        if self.sense and self.data.time >= self._next - 1e-9:
            self._sample()
        return r

    def cop(self):
        if not self.sense:
            return super().cop()
        _, pos, r = self._meas()
        loads = [float(r[0].sum()), float(r[1].sum())]
        den = sum(loads)
        if den <= 1.0:
            return None, loads
        cop = (r[:, :, None] * pos).sum(axis=(0, 1))[:2] / den
        return cop, loads

    def _with_com(self, fn, *a):
        if not self.sense:
            return fn(*a)
        real = self.data
        self.data = _Proxy(real, self._meas()[0], self.pelvis)
        try:
            return fn(*a)
        finally:
            self.data = real

    def support(self):
        return self._with_com(super().support)

    def balance_loop(self):
        return self._with_com(super().balance_loop)


def one(case, scene, mean, gust, wdir, seed="0"):
    mean, gust = float(mean), float(gust)
    st.WIND = dict(mean=mean, gust=gust, dir=wdir, seed=int(seed)) if mean or gust else None
    rig = SensedRig(case, int(seed))
    rig.reset()
    fell = []

    def hook(r):
        if not fell and r.data.xmat[r.pelvis][8] < 0.94:
            fell.append((r.phase or "-").split(" ")[0] + "@%.0fs" % r.data.time)
    rig.hook = hook
    fns = {k: fn for k, t, n, fn in st.scenarios()}
    fns["stand"] = lambda r: r.run(20.0)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        fns[scene](rig)
    gate = "g" if "gate timed out" in out.getvalue() else ""
    print("RESULT %s%s %s %.0f" % ("S" if rig.standing() else "F", gate, fell[0] if fell else "-",
                                   sum(s["e_j"] for s in rig.stats.values())))


def sweep(cases, scenes, winds, seeds):
    runs = [(c, s, *w, sd) for s in scenes for w in winds for c in cases for sd in seeds]
    live, res, todo = [], {}, list(runs)
    while todo or live:
        while todo and len(live) < int(os.environ.get("JOBS", 14)):
            r = todo.pop(0)
            live.append((r, subprocess.Popen([sys.executable, __file__, "one", *r],
                                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)))
        r, p = live.pop(0)
        out = p.communicate()[0]
        ln = [x for x in out.splitlines() if x.startswith("RESULT")]
        res[r] = " ".join(ln[0].split()[1:]) if ln else "E " + out.strip()[-80:].replace("\n", " ")
    print("%-9s %-16s" % ("scene", "wind") + "".join("%-24s" % c for c in cases))
    for s in scenes:
        for w in winds:
            for sd in seeds:
                print("%-9s %-16s" % (s, ",".join(w) + " s" + sd) + "".join("%-24s" % res[(c, s, *w, sd)] for c in cases))


class CausalChannel:
    """Causal sample-and-hold channel: sample at `rate` Hz, arrives at `t_sample + age + jitter`."""

    def __init__(self, rate=1000.0, age=0.0, jitter=0.0, rng=None):
        self.dt = 1.0 / float(rate)
        self.age = float(age)
        self.jitter = float(jitter)
        self.rng = rng
        self.buf = []
        self.next_t = 0.0
        self.pushes = 0

    def push(self, t, val):
        jit = abs(self.rng.normal(0.0, self.jitter)) if (self.jitter > 0.0 and self.rng is not None) else 0.0
        t_arr = t + self.age + jit
        if not self.buf or t_arr >= self.buf[-1][0]:
            self.buf.append((t_arr, t, val))
        else:
            # keep causal order if jitter reorders two close samples
            self.buf.append((t_arr, t, val))
            self.buf.sort(key=lambda x: x[0])
        if len(self.buf) > 128:
            self.buf.pop(0)
        self.next_t += self.dt
        self.pushes += 1

    def read(self, t_now):
        b = self.buf
        j = len(b) - 1
        while j > 0 and b[j][0] > t_now + 1e-9:
            j -= 1
        return b[j][2]


_VIEW_FIELDS = (
    "_com_f", "_e_prev", "_com_v", "_v_prev", "_dist", "_dist_ref", "_lean", "_lean_q",
    "_cp_i", "_ank_w", "_load_f", "_still", "_quiet", "_off_prev", "_hip_i", "_roll_i",
    "_ss_i", "_shift_hold", "_swing_free", "_swing_roll_f", "_single", "_single_prev",
    "_grounded", "_unload_t", "com_margin", "com_share", "cop_cmd", "lean_xy",
    "ankle_offset", "hip_lean", "hip_shift", "ankle_off", "ankle_roll", "hip_roll_cmd",
)


def _copy_val(v):
    if isinstance(v, np.ndarray):
        return v.copy()
    if isinstance(v, dict):
        return {k: _copy_val(x) for k, x in v.items()}
    if isinstance(v, list):
        return [_copy_val(x) for x in v]
    return v


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ])


def _quat_from_rotvec(v):
    ang = float(np.linalg.norm(v))
    if ang < 1e-12:
        return np.array([1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]])
    ha = 0.5 * ang
    s = math.sin(ha) / ang
    return np.array([math.cos(ha), v[0] * s, v[1] * s, v[2] * s])


def _quat_to_mat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class PerPathSensedRig(st.Rig):
    """Opt-in per-path causal sensor/bus/command model (docs/61).

    Paths (each dict(rate=1000, age=0.0, jitter=0.0)):
      - imu: pelvis pose qpos[rq:rq+7] (orientation + world pos)
      - enc: own-leg + spine joint angles (used in joint loop if enc_in_joint and kinematics if enc_in_bal)
      - load: own sole 4-corner loads
      - can: other leg's joint angles & sole loads + upper-body joint angles
      - cmd: motor ctrl ZOH + age + optional 12-bit PCA9685 quantization (quant=4096)
    Each leg node ("L", "R") runs its own copy of balance_loop() with fresh own-leg data and CAN-delayed other leg.
    """

    def __init__(self, paths=None, seed=0, enc_in_joint=True, enc_in_bal=True, two_views=True):
        self.paths = dict(
            imu=dict(rate=1000, age=0.0, jitter=0.0, tilt_bias_deg=0.0, tilt_ou_deg=0.0, tilt_ou_tau=1.0,
                     tilt_smooth_deg=0.0,
                     tilt_white_deg=0.0, yaw_drift_dps=0.0, fusion=0, gyro_noise=0.0011, gyro_bias=0.0087,
                     acc_noise=0.015, acc_bias=0.25, kp_acc=1.0, pos_from_foot=0, bias_fixed=0),
            enc=dict(rate=1000, age=0.0, jitter=0.0, bits=0, inl_deg=0.0, inl_fixed=0, noise_deg=0.0, lpf_tau=0.0),
            load=dict(rate=1000, age=0.0, jitter=0.0, gain=0.0, noise=0.0),
            can=dict(rate=1000, age=0.0, jitter=0.0),
            cmd=dict(rate=1000, age=0.0, jitter=0.0, quant=0),
        )
        if paths:
            for k, v in paths.items():
                self.paths[k] = self.paths[k] | v
        self.enc_in_joint = enc_in_joint
        self.enc_in_bal = enc_in_bal
        self.two_views = two_views
        self._prng = np.random.default_rng(2000 + seed)
        self._nrng = np.random.default_rng(3000 + seed)
        self._smooth_rng = np.random.default_rng(7000 + seed)
        self._kin_data = None
        self._pos_data = None
        self._in_perpath_control = False
        super().__init__()
        self._leg_l_q = [w["q"] for w in self.w if ".L_" in w["name"] and w["name"].split(".")[0] in ("thigh", "shank", "foot")]
        self._leg_r_q = [w["q"] for w in self.w if ".R_" in w["name"] and w["name"].split(".")[0] in ("thigh", "shank", "foot")]
        self._torso_q = [w["q"] for w in self.w if w["name"].startswith("spine_")]
        self._upper_q = [w["q"] for w in self.w if w["q"] not in set(self._leg_l_q + self._leg_r_q + self._torso_q)]

    def reset(self):
        super().reset()
        self._kin_data = mujoco.MjData(self.model)
        self._kin_data.qpos[:] = self.data.qpos
        mujoco.mj_kinematics(self.model, self._kin_data)
        mujoco.mj_comPos(self.model, self._kin_data)
        self._pos_data = mujoco.MjData(self.model)
        self._ch = {k: CausalChannel(self.paths[k]["rate"], self.paths[k]["age"], self.paths[k].get("jitter", 0.0),
                                     self._prng) for k in ("imu", "enc", "load", "can", "cmd")}
        self._prev_enc_q = None
        self._prev_enc_t = None
        self._enc_dq = np.zeros(self.model.nq)
        # Opt-in noise / fusion state
        imu_c = self.paths["imu"]
        enc_c = self.paths["enc"]
        load_c = self.paths["load"]
        if imu_c.get("bias_fixed", 0):
            th = self._nrng.uniform(0.0, 2.0 * math.pi)
            self._imu_tilt_bias = math.radians(imu_c["tilt_bias_deg"]) * np.array([math.cos(th), math.sin(th)])
            gv = self._nrng.standard_normal(3)
            av = self._nrng.standard_normal(3)
            self._imu_gyro_bias = imu_c["gyro_bias"] * gv / max(1e-12, float(np.linalg.norm(gv)))
            self._imu_acc_bias = imu_c["acc_bias"] * av / max(1e-12, float(np.linalg.norm(av)))
        else:
            self._imu_tilt_bias = math.radians(imu_c["tilt_bias_deg"]) * self._nrng.standard_normal(2)
            self._imu_gyro_bias = imu_c["gyro_bias"] * self._nrng.standard_normal(3)
            self._imu_acc_bias = imu_c["acc_bias"] * self._nrng.standard_normal(3)
        self._imu_tilt_ou = np.zeros(2)
        self._imu_smooth = np.zeros(2)
        self._imu_smooth_rate = np.zeros(2)
        self._imu_q_est = self.data.qpos[self.rq + 3:self.rq + 7].copy()
        self._imu_last_t = 0.0
        if enc_c.get("inl_fixed", 0):
            self._enc_inl_amp = math.radians(enc_c["inl_deg"]) * np.ones(self.model.nq)
        else:
            self._enc_inl_amp = math.radians(enc_c["inl_deg"]) * self._nrng.uniform(-1.0, 1.0, self.model.nq)
        self._enc_inl_phase = self._nrng.uniform(0.0, 2.0 * math.pi, self.model.nq)
        self._enc_filt_q = None
        self._load_gain = 1.0 + load_c["gain"] * self._nrng.standard_normal((2, 4))
        self._stance_foot_idx = 0
        self._stance_anchor = self.data.xpos[self.feet[0]] + self.data.xmat[self.feet[0]].reshape(3, 3) @ np.array(st.SOLE_CENTRE)

        self._views = {s: {f: _copy_val(getattr(self, f)) for f in _VIEW_FIELDS if hasattr(self, f)} for s in ("L", "R")}
        self._roll_i_seen = self._roll_i
        self._active_view = None
        self._active_loads = None
        self._sample_all(0.0, force=True)

    def _corners_raw(self):
        m, d = self.model, self.data
        f6 = np.zeros(6)
        out = np.zeros((2, 4))
        for i in range(d.ncon):
            c = d.contact[i]
            if self.floor not in (c.geom1, c.geom2):
                continue
            other = c.geom2 if c.geom1 == self.floor else c.geom1
            if m.geom_contype[other] & 2:
                continue
            for k, b in enumerate(self.feet):
                if m.geom_bodyid[other] != b:
                    continue
                mujoco.mj_contactForce(m, d, i, f6)
                R = d.xmat[b].reshape(3, 3)
                c0 = d.xpos[b] + R @ np.array(st.SOLE_CENTRE)
                p = R.T @ (c.pos - c0)
                u = np.clip((p[0] / SH[0] + 1) / 2, 0, 1)
                v = np.clip((p[1] / SH[1] + 1) / 2, 0, 1)
                w = [(1 - u) * (1 - v), (1 - u) * v, u * (1 - v), u * v]
                out[k] += f6[0] * np.array(w)
        return out

    def _sample_enc_values(self, t):
        enc_c = self.paths["enc"]
        q_now = self.data.qpos.copy()
        if enc_c["inl_deg"] > 0.0 or enc_c["noise_deg"] > 0.0 or enc_c["lpf_tau"] > 0.0 or enc_c["bits"] > 0:
            q_m = q_now.copy()
            if enc_c["inl_deg"] > 0.0:
                q_m = q_m + self._enc_inl_amp * np.sin(q_m + self._enc_inl_phase)
            if enc_c["noise_deg"] > 0.0:
                q_m = q_m + math.radians(enc_c["noise_deg"]) * self._nrng.standard_normal(self.model.nq)
            if enc_c["lpf_tau"] > 0.0:
                dt_e = (t - self._prev_enc_t) if self._prev_enc_t is not None else (1.0 / enc_c["rate"])
                a_e = dt_e / (enc_c["lpf_tau"] + dt_e)
                if self._enc_filt_q is None:
                    self._enc_filt_q = q_m.copy()
                else:
                    self._enc_filt_q = self._enc_filt_q + a_e * (q_m - self._enc_filt_q)
                q_m = self._enc_filt_q.copy()
            if enc_c["bits"] > 0:
                step = (2.0 * math.pi) / float(1 << int(enc_c["bits"]))
                for w in self.w:
                    qi = w["q"]
                    q_m[qi] = round(q_m[qi] / step) * step
            q_now = q_m
        if self._prev_enc_q is not None and t > self._prev_enc_t + 1e-9:
            dq_now = (q_now - self._prev_enc_q) / (t - self._prev_enc_t)
        else:
            dq_now = np.zeros(self.model.nq)
        self._prev_enc_q = q_now
        self._prev_enc_t = t
        return q_now, dq_now

    def _sample_load_values(self):
        raw = self._corners_raw()
        load_c = self.paths["load"]
        if load_c["gain"] > 0.0 or load_c["noise"] > 0.0:
            r = np.clip(self._load_gain * raw + load_c["noise"] * self._nrng.standard_normal(raw.shape), 0.0, 400.0)
            return np.where(r < 1.0, 0.0, r)
        return raw

    def _sample_imu_value(self, t):
        d = self.data
        imu_c = self.paths["imu"]
        pose = d.qpos[self.rq:self.rq + 7].copy()
        if imu_c["fusion"]:
            dt_i = max(1e-4, t - self._imu_last_t) if t > self._imu_last_t else (1.0 / imu_c["rate"])
            self._imu_last_t = t
            R_true = _quat_to_mat(pose[3:7])
            # Body-frame angular velocity and specific force (world qacc - g, rotated to body)
            omega = d.qvel[3:6] + self._imu_gyro_bias + imu_c["gyro_noise"] * self._nrng.standard_normal(3)
            acc_world = d.qacc[0:3] - np.array([0.0, 0.0, -9.81])
            acc_body = R_true.T @ acc_world + self._imu_acc_bias + imu_c["acc_noise"] * self._nrng.standard_normal(3)
            # Complementary/Mahony attitude step on quaternion
            R_est = _quat_to_mat(self._imu_q_est)
            a_norm = float(np.linalg.norm(acc_body))
            corr = np.zeros(3)
            if a_norm > 1.0:
                v_acc = acc_body / a_norm
                v_est = R_est.T @ np.array([0.0, 0.0, 1.0])
                corr = float(imu_c["kp_acc"]) * np.cross(v_acc, v_est)
            dq = _quat_from_rotvec((omega + corr) * dt_i)
            q_new = _quat_mul(self._imu_q_est, dq)
            self._imu_q_est = q_new / float(np.linalg.norm(q_new))
            pose[3:7] = self._imu_q_est
        elif (imu_c["tilt_bias_deg"] > 0.0 or imu_c["tilt_ou_deg"] > 0.0
              or imu_c["tilt_white_deg"] > 0.0 or imu_c["yaw_drift_dps"] > 0.0 or imu_c["tilt_smooth_deg"] > 0.0):
            dt_i = max(1e-4, t - self._imu_last_t) if t > self._imu_last_t else (1.0 / imu_c["rate"])
            dt_s = t - self._imu_last_t
            self._imu_last_t = t
            if imu_c["tilt_smooth_deg"] > 0.0 and dt_s > 0.0:
                # Critically damped 2nd-order noise: same rms and ~tau correlation as the OU term, but its
                # rate is finite, so 1 kHz differentiation does not turn it into velocity noise.
                a = 2.0 / max(1e-3, imu_c["tilt_ou_tau"])
                sig = math.radians(imu_c["tilt_smooth_deg"])
                self._imu_smooth_rate += ((-2.0 * a * self._imu_smooth_rate - a * a * self._imu_smooth) * dt_s
                                          + sig * math.sqrt(4.0 * a ** 3 * dt_s) * self._smooth_rng.standard_normal(2))
                self._imu_smooth += self._imu_smooth_rate * dt_s
            if imu_c["tilt_ou_deg"] > 0.0:
                tau = max(1e-3, imu_c["tilt_ou_tau"])
                sig = math.radians(imu_c["tilt_ou_deg"])
                self._imu_tilt_ou += (-self._imu_tilt_ou * dt_i / tau
                                      + sig * math.sqrt(2.0 * dt_i / tau) * self._nrng.standard_normal(2))
            white = math.radians(imu_c["tilt_white_deg"]) * self._nrng.standard_normal(2) if imu_c["tilt_white_deg"] > 0.0 else 0.0
            rp = self._imu_tilt_bias + self._imu_tilt_ou + self._imu_smooth + white
            yaw = math.radians(imu_c["yaw_drift_dps"]) * t
            q_tilt = _quat_from_rotvec(np.array([rp[0], rp[1], 0.0]))
            q_yaw = _quat_from_rotvec(np.array([0.0, 0.0, yaw]))
            pose[3:7] = _quat_mul(q_yaw, _quat_mul(q_tilt, pose[3:7]))
        return pose

    def _sample_all(self, t, force=False):
        if force or t >= self._ch["imu"].next_t - 1e-9:
            self._ch["imu"].push(t, self._sample_imu_value(t))
        if force or t >= self._ch["enc"].next_t - 1e-9:
            self._ch["enc"].push(t, self._sample_enc_values(t))
        if force or t >= self._ch["load"].next_t - 1e-9:
            self._ch["load"].push(t, self._sample_load_values())
        if force or t >= self._ch["can"].next_t - 1e-9:
            can_q = self._prev_enc_q.copy() if self._prev_enc_q is not None else self.data.qpos.copy()
            can_l = self._ch["load"].buf[-1][2].copy() if self._ch["load"].buf else self._corners_raw()
            self._ch["can"].push(t, (can_q, can_l))

    def _build_view_kinematics(self, side, t_now):
        d, kd = self.data, self._kin_data
        kd.qpos[:] = d.qpos
        if not self._is_zero_delay():
            imu_q = self._ch["imu"].read(t_now)
            kd.qpos[self.rq:self.rq + 7] = imu_q
            enc_q, _ = self._ch["enc"].read(t_now)
            can_q, can_loads = self._ch["can"].read(t_now)
            own_loads = self._ch["load"].read(t_now)
            if self.enc_in_bal:
                own_q = self._leg_l_q if side == "L" else self._leg_r_q
                other_q = self._leg_r_q if side == "L" else self._leg_l_q
                for qi in own_q + self._torso_q:
                    kd.qpos[qi] = enc_q[qi]
                for qi in other_q + self._upper_q:
                    kd.qpos[qi] = can_q[qi]
            else:
                for qi in self._leg_r_q + self._upper_q if side == "L" else self._leg_l_q + self._upper_q:
                    kd.qpos[qi] = can_q[qi]
            if self.paths["imu"].get("pos_from_foot", 0):
                # Derive pelvis world position from stance foot + delayed encoders + delayed pelvis orientation
                st_idx = 1 if self.swing == "L" else (0 if self.swing == "R" else (0 if own_loads[0].sum() >= can_loads[1].sum() else 1))
                if st_idx != self._stance_foot_idx:
                    b_st = self.feet[st_idx]
                    self._stance_anchor = d.xpos[b_st] + d.xmat[b_st].reshape(3, 3) @ np.array(st.SOLE_CENTRE)
                    self._stance_foot_idx = st_idx
                pd = self._pos_data
                pd.qpos[:] = kd.qpos
                pd.qpos[self.rq:self.rq + 3] = 0.0
                mujoco.mj_kinematics(self.model, pd)
                b_st = self.feet[self._stance_foot_idx]
                sole_rel = pd.xpos[b_st] + pd.xmat[b_st].reshape(3, 3) @ np.array(st.SOLE_CENTRE)
                kd.qpos[self.rq:self.rq + 3] = self._stance_anchor - sole_rel
            loads = np.array([own_loads[0], can_loads[1]]) if side == "L" else np.array([can_loads[0], own_loads[1]])
        else:
            loads = self._corners_raw()
        mujoco.mj_kinematics(self.model, kd)
        mujoco.mj_comPos(self.model, kd)
        return loads

    def _is_zero_delay(self):
        imu_c, enc_c, load_c = self.paths["imu"], self.paths["enc"], self.paths["load"]
        has_noise = (imu_c["tilt_bias_deg"] > 0.0 or imu_c["tilt_ou_deg"] > 0.0 or imu_c["tilt_white_deg"] > 0.0
                     or imu_c["tilt_smooth_deg"] > 0.0 or imu_c["yaw_drift_dps"] > 0.0 or imu_c["fusion"] > 0 or imu_c["pos_from_foot"] > 0
                     or enc_c["bits"] > 0 or enc_c["inl_deg"] > 0.0 or enc_c["noise_deg"] > 0.0 or enc_c["lpf_tau"] > 0.0
                     or load_c["gain"] > 0.0 or load_c["noise"] > 0.0)
        return (not has_noise
                and all(self.paths[k]["rate"] >= 1000 and self.paths[k]["age"] == 0.0 and self.paths[k].get("jitter", 0.0) == 0.0
                        for k in ("imu", "enc", "load", "can", "cmd"))
                and self.paths["cmd"].get("quant", 0) == 0)

    def _load_view(self, side):
        for f, v in self._views[side].items():
            setattr(self, f, v)

    def _save_view(self, side):
        self._views[side] = {f: getattr(self, f) for f in _VIEW_FIELDS if hasattr(self, f)}

    def soles(self, update=False):
        if self._in_perpath_control:
            return self._last_soles
        if self._active_view is None:
            return super().soles(update=update)
        kd = self._kin_data
        _, loads = self.cop()
        out = []
        dt = self.model.opt.timestep
        for i, (b, load) in enumerate(zip(self.feet, loads)):
            c = self.loc(kd.xpos[b] + kd.xmat[b].reshape(3, 3) @ np.array(st.SOLE_CENTRE))
            if update:
                thr = (st.GROUND_LOAD if self._grounded[i] else 3 * st.GROUND_LOAD) * self.mass * 9.81
                self._unload_t[i] = self._unload_t[i] + dt if load <= thr else 0.0
                swing = self.swing == "LR"[i]
                self._grounded[i] = not swing and (load > thr or self._unload_t[i] < st.UNLOAD_T)
            out.append((c, self._grounded[i]))
        return out

    def cop(self):
        if self._active_view is None:
            return super().cop()
        kd = self._kin_data
        r = self._active_loads
        loads = [float(r[0].sum()), float(r[1].sum())]
        den = sum(loads)
        if den <= 1.0:
            return None, loads
        pos = np.zeros((2, 4, 3))
        for k, b in enumerate(self.feet):
            R = kd.xmat[b].reshape(3, 3)
            c0 = kd.xpos[b] + R @ np.array(st.SOLE_CENTRE)
            pos[k] = c0 + CORNERS @ R.T
        cop = (r[:, :, None] * pos).sum(axis=(0, 1))[:2] / den
        return self.loc(cop), loads

    def com_est(self):
        if self._active_view is None:
            return super().com_est()
        com = self.loc(self._kin_data.subtree_com[self.pelvis])
        kg, at = getattr(self, "_felt_f", (0.0, None))
        if kg <= 0.05 or at is None:
            return com
        return (self.mass * com + kg * self.loc(at)) / (self.mass + kg)

    def balance_loop(self):
        if self._in_perpath_control:
            return None
        return super().balance_loop()

    def control(self):
        t_now = self.data.time
        self._sample_all(t_now)
        if self._is_zero_delay() and not self.two_views:
            return super().control()

        roll_i_delta = self._roll_i - self._roll_i_seen
        for s in ("L", "R"):
            if "_roll_i" in self._views[s]:
                self._views[s]["_roll_i"] += roll_i_delta

        sides = ("L", "R") if self.two_views else ("L",)
        out_l, out_r = None, None
        for side in sides:
            self._load_view(side)
            self._active_view = side
            self._active_loads = self._build_view_kinematics(side, t_now)
            self._last_soles = self.soles(update=True)
            super().balance_loop()
            self._save_view(side)
            if side == "L":
                out_l = self._views["L"]
            else:
                out_r = self._views["R"]
        self._active_view = None
        if self.two_views:
            self.ankle_off = {"L": out_l["ankle_off"]["L"], "R": out_r["ankle_off"]["R"]}
            self.ankle_roll = {"L": out_l["ankle_roll"]["L"], "R": out_r["ankle_roll"]["R"]}
            self.hip_roll_cmd = {"L": out_l["hip_roll_cmd"]["L"], "R": out_r["hip_roll_cmd"]["R"]}
            self._lean_q = out_l["_lean_q"]
            self.hip_lean = out_l["hip_lean"]
            self.hip_shift = 0.5 * (out_l["hip_shift"] + out_r["hip_shift"])
            self._still = min(out_l["_still"], out_r["_still"])
            self._quiet = min(out_l["_quiet"], out_r["_quiet"])
            self.com_share = (0.5 * (out_l["com_share"][0] + out_r["com_share"][0]),
                              0.5 * (out_l["com_share"][1] + out_r["com_share"][1]))
            self._roll_i = out_l["_roll_i"]
        self._roll_i_seen = self._roll_i

        # Joint-loop control using encoder path if enabled and non-zero delay
        enc_cfg = self.paths["enc"]
        use_enc_jnt = self.enc_in_joint and (
            enc_cfg["rate"] < 1000 or enc_cfg["age"] > 0.0 or enc_cfg.get("jitter", 0.0) > 0.0
            or enc_cfg["bits"] > 0 or enc_cfg["inl_deg"] > 0.0 or enc_cfg["noise_deg"] > 0.0 or enc_cfg["lpf_tau"] > 0.0
        )
        d = self.data
        saved_q = saved_dq = None
        if use_enc_jnt:
            enc_q, enc_dq = self._ch["enc"].read(t_now)
            saved_q = d.qpos.copy()
            saved_dq = d.qvel.copy()
            for w in self.w:
                d.qpos[w["q"]] = enc_q[w["q"]]
                d.qvel[w["dq"]] = enc_dq[w["q"]]
        self._in_perpath_control = True
        try:
            super().control()
        finally:
            self._in_perpath_control = False
            if saved_q is not None:
                d.qpos[:] = saved_q
                d.qvel[:] = saved_dq

        # Motor command path: ZOH + age + optional PCA9685 12-bit quantization
        cmd_cfg = self.paths["cmd"]
        if cmd_cfg["rate"] < 1000 or cmd_cfg["age"] > 0.0 or cmd_cfg.get("jitter", 0.0) > 0.0 or cmd_cfg.get("quant", 0) > 0:
            if t_now >= self._ch["cmd"].next_t - 1e-9 or not self._ch["cmd"].buf:
                c_now = d.ctrl.copy()
                q_steps = int(cmd_cfg.get("quant", 0))
                if q_steps > 0:
                    c_now = np.round(c_now * q_steps) / q_steps
                self._ch["cmd"].push(t_now, c_now)
            d.ctrl[:] = self._ch["cmd"].read(t_now)


def _apply_jitter_2pct(seed):
    rng = np.random.default_rng(10000 + int(seed))
    keys = ("CP_GAIN", "CP_KI", "BAL_TAU", "ROLL_KP", "ROLL_KD",
            "TP_A", "TP_B", "STEP_LEN", "HOVER_H", "LAND_LOAD", "KG", "KDG")
    for k in keys:
        v = getattr(st, k)
        dv = 0.02 * (abs(v) if abs(v) > 0.05 else 0.05) * float(rng.standard_normal())
        nv = max(1e-4, v + dv) if k in ("BAL_TAU", "TP_A", "TP_B", "STEP_LEN", "HOVER_H", "LAND_LOAD", "KG", "KDG") else (v + dv)
        setattr(st, k, nv)


def _rig_flags(rig, title):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rig.report(title)
    for ln in buf.getvalue().splitlines():
        if "flags:" in ln:
            return ln.split("flags:", 1)[1].strip()
    return "none"


def zerocheck():
    """Point (a) & review #2: verify zero-delay kinematics parity AND behaviour vs st.Rig across all 8 scenes."""
    fns = {k: fn for k, t, n, fn in st.scenarios()}
    scenes = ("push10", "push20", "push30", "push40", "gust", "onefoot", "step", "walk")
    for scene in scenes:
        st.WIND = dict(mean=10.0, gust=1.5, dir="head", seed=0) if scene == "gust" else None
        rig_ref = st.Rig()
        rig_pp = PerPathSensedRig(two_views=True)
        rig_ref.reset()
        rig_pp.reset()
        max_com_fwd = max_sole_fwd = max_foot_fwd = max_com_raw = 0.0
        kd_ref = mujoco.MjData(rig_ref.model)

        def hook_cmp(r):
            nonlocal max_com_fwd, max_sole_fwd, max_foot_fwd, max_com_raw
            kd_ref.qpos[:] = r.data.qpos
            mujoco.mj_kinematics(r.model, kd_ref)
            mujoco.mj_comPos(r.model, kd_ref)
            r._active_view = "L"
            r._active_loads = r._build_view_kinematics("L", r.data.time)
            com_pp = r.com_est()
            soles_pp = r.soles(update=False)
            foot_pp = [r._kin_data.xpos[b][:2].copy() for b in r.feet]
            r._active_view = None
            com_raw = r.loc(r.data.subtree_com[r.pelvis])
            com_fwd = r.loc(kd_ref.subtree_com[r.pelvis])
            soles_fwd = [r.loc(kd_ref.xpos[b] + kd_ref.xmat[b].reshape(3, 3) @ np.array(st.SOLE_CENTRE)) for b in r.feet]
            foot_fwd = [kd_ref.xpos[b][:2] for b in r.feet]
            max_com_fwd = max(max_com_fwd, float(np.max(np.abs(com_pp - com_fwd))))
            max_com_raw = max(max_com_raw, float(np.max(np.abs(com_pp - com_raw))))
            for sp, sf in zip(soles_pp, soles_fwd):
                max_sole_fwd = max(max_sole_fwd, float(np.max(np.abs(sp[0] - sf))))
            for fp, ff in zip(foot_pp, foot_fwd):
                max_foot_fwd = max(max_foot_fwd, float(np.max(np.abs(fp - ff))))

        if scene in ("step", "walk"):
            rig_pp.hook = hook_cmp
        out_ref, out_pp = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out_ref):
            fns[scene](rig_ref)
        with contextlib.redirect_stdout(out_pp):
            fns[scene](rig_pp)
        e_ref = sum(s["e_j"] for s in rig_ref.stats.values())
        e_pp = sum(s["e_j"] for s in rig_pp.stats.values())
        f_ref, f_pp = _rig_flags(rig_ref, scene), _rig_flags(rig_pp, scene)
        pct = 100.0 * (e_pp - e_ref) / max(e_ref, 1e-9)
        extra = (f" | max_com_fwd={max_com_fwd:.3e} max_sole_fwd={max_sole_fwd:.3e} max_foot_fwd={max_foot_fwd:.3e}"
                 f" (vs pre-step={max_com_raw:.3e})") if scene in ("step", "walk") else ""
        print(f"ZEROCHECK {scene:<8s}: stand={rig_ref.standing()}/{rig_pp.standing()} E={e_ref:.2f}/{e_pp:.2f} J ({pct:+.2f}%) flags=[{f_ref}]==[{f_pp}]{extra}")
        assert rig_ref.standing() == rig_pp.standing(), f"{scene} standing mismatch"
        assert f_ref == f_pp, f"{scene} flags mismatch: {f_ref} vs {f_pp}"
        assert abs(e_pp - e_ref) < max(0.03 * e_ref, 2.5), f"{scene} energy diff {e_pp - e_ref:+.2f} J ({pct:+.2f}%)"
        if scene in ("step", "walk"):
            assert max_com_fwd < 1e-12 and max_sole_fwd < 1e-12 and max_foot_fwd < 1e-12


def _parse_paths(spec):
    """Parse 'can:rate=50,age=0.002;imu:rate=400,age=0.0025' -> paths dict."""
    paths = {}
    if not spec or spec == "ideal":
        return paths
    for part in spec.split(";"):
        if not part.strip():
            continue
        name, kv_str = part.split(":", 1)
        d = {}
        for kv in kv_str.split(","):
            k, v = kv.split("=", 1)
            d[k] = int(v) if k == "quant" else float(v)
        paths[name] = d
    return paths


def perpath_one(spec, scene, seed="0", jitter_pct="2", enc_joint="1", enc_bal="1", two_views="1"):
    st.WIND = dict(mean=10.0, gust=1.5, dir="head", seed=int(seed)) if scene == "gust" else None
    if int(jitter_pct) > 0:
        _apply_jitter_2pct(int(seed))
    paths = _parse_paths(spec)
    rig = PerPathSensedRig(paths=paths, seed=int(seed), enc_in_joint=bool(int(enc_joint)),
                           enc_in_bal=bool(int(enc_bal)), two_views=bool(int(two_views)))
    rig.reset()
    fell = []

    def hook(r):
        if not fell and r.data.xmat[r.pelvis][8] < 0.94:
            fell.append((r.phase or "-").split(" ")[0] + "@%.1fs" % r.data.time)
    rig.hook = hook
    fns = {k: fn for k, t, n, fn in st.scenarios()}
    fns["stand"] = lambda r: r.run(20.0)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        fns[scene](rig)
    gate = "g" if "gate timed out" in out.getvalue() else ""
    e_j = sum(s["e_j"] for s in rig.stats.values())
    sf = min((rig.by_name[nm]["p"]["break_n"] / max(s["fA"], s["fB"], 1e-6) for nm, s in rig.stats.items()), default=99.0)
    hot = max((s["hot_max"] for s in rig.stats.values()), default=0.0)
    print(f"RESULT {'S' if rig.standing() else 'F'}{gate} {fell[0] if fell else '-'} {e_j:.1f} {sf:.1f} {hot:.2f}")


def perpath_sweep(specs, scenes, seeds, jitter_pct="2", enc_joint="1", enc_bal="1", two_views="1"):
    runs = [(sp, sc, sd) for sp in specs for sc in scenes for sd in seeds]
    jobs = min(12, int(os.environ.get("JOBS", 6)))
    live, res, todo = [], {}, list(runs)
    while todo or live:
        while todo and len(live) < jobs:
            sp, sc, sd = todo.pop(0)
            live.append(((sp, sc, sd), subprocess.Popen(
                [sys.executable, __file__, "perpath_one", sp, sc, str(sd), str(jitter_pct),
                 str(enc_joint), str(enc_bal), str(two_views)],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)))
        key, p = live.pop(0)
        out = p.communicate()[0]
        ln = [x for x in out.splitlines() if x.startswith("RESULT")]
        res[key] = ln[0].split()[1:] if ln else ["E", out.strip()[-60:].replace("\n", " "), "0", "0", "0"]
    for sp in specs:
        print(f"=== {sp} ===")
        for sc in scenes:
            rows = [res[(sp, sc, sd)] for sd in seeds]
            ok = sum(1 for r in rows if r[0] == "S")
            sg = sum(1 for r in rows if r[0] == "Sg")
            es = [float(r[2]) for r in rows if r[0] == "S"]
            e_mean = f"{np.mean(es):.1f}" if es else "-"
            e_std = f"{np.std(es):.1f}" if len(es) > 1 else "-"
            fails = ",".join(f"s{sd}:{r[0]}@{r[1]}" for sd, r in zip(seeds, rows) if r[0] != "S")
            sg_note = f" (Sg={sg})" if sg else ""
            print(f"  {sc:<9s}: {ok}/{len(seeds)} stand{sg_note} | E={e_mean}±{e_std} J" + (f" | fails={fails}" if fails else ""))


def ratecheck():
    """Verify CausalChannel achieves requested sample rates on a 1 ms tick grid."""
    for rate in (1000, 500, 400, 320, 200, 100, 80, 50):
        ch = CausalChannel(rate=rate, age=0.0, jitter=0.0)
        for ms in range(10000):
            t = ms * 0.001
            if ms == 0 or t >= ch.next_t - 1e-9:
                ch.push(t, ms)
        got = ch.pushes / 10.0
        print(f"RATECHECK {rate:>4d} Hz -> {got:6.1f} Hz ({ch.pushes}/10s)")
        assert abs(got - rate) <= 0.2, f"rate {rate} achieved {got}"


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "one":
        one(*sys.argv[2:])
    elif cmd == "zerocheck":
        zerocheck()
    elif cmd == "ratecheck":
        ratecheck()
    elif cmd == "perpath_one":
        perpath_one(*sys.argv[2:])
    elif cmd == "perpath":
        a = dict(x.split("=", 1) for x in sys.argv[2:])
        perpath_sweep(
            a.get("specs", "ideal").split("|"),
            a.get("scenes", "push10,push20,push30,push40,gust,onefoot,step,walk").split(","),
            a.get("seeds", "0,1,2,3,4").split(","),
            a.get("jitter", "2"),
            a.get("enc_joint", "1"),
            a.get("enc_bal", "1"),
            a.get("two_views", "1"),
        )
    else:
        a = dict(x.split("=", 1) for x in sys.argv[2:])
        winds = [tuple(w.split(":")) for w in a.get("winds", "0:0:head").split(",")]
        sweep(a.get("cases", ",".join(CASES)).split(","), a.get("scenes", "stand").split(","), winds,
              a.get("seeds", "0").split(","))
