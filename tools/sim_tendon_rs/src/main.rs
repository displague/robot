use std::path::{Path, PathBuf};
use std::time::Instant;

use sim_tendon_rs::config::Config;
use sim_tendon_rs::rig::{export_model_bundle, ModelBundle, Rig};
use sim_tendon_rs::scenarios::{onefoot, push, shift, stand, take_step};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(|s| s.as_str()) == Some("--sweep") {
        run_sweep(&args[1..]);
        return;
    }

    let mut only: Option<Vec<String>> = None;
    let mut stiff = false;
    let mut dump_trace: Option<PathBuf> = None;
    let mut kvs: Vec<(String, String)> = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--only" => {
                only = Some(args[i + 1].split(',').map(|s| s.to_string()).collect());
                i += 2;
            }
            "--stiff-mini" => {
                stiff = true;
                i += 1;
            }
            "--dump-trace" => {
                dump_trace = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            s if s.contains('=') => {
                let (k, v) = s.split_once('=').unwrap();
                kvs.push((k.to_string(), v.to_string()));
                i += 1;
            }
            other => {
                eprintln!("Unknown arg: {other}");
                std::process::exit(2);
            }
        }
    }

    let valid_scenes = ["stand", "push10", "push20", "push30", "push40", "shift", "onefoot", "step", "walk"];
    if let Some(ref only_list) = only {
        for s in only_list {
            if !valid_scenes.contains(&s.as_str()) {
                eprintln!("unsupported scene '{s}' (supported: {}; wind, chair/sit, sustained, 1kg, squat, getup, duo are Python-only)", valid_scenes.join(", "));
                std::process::exit(2);
            }
        }
    }

    let mut cfg = Config::default();
    for (k, v) in &kvs {
        if let Err(e) = cfg.apply_kv(k, v) {
            eprintln!("error: {e}");
            std::process::exit(2);
        }
    }
    let repo = PathBuf::from(".");
    let masses = std::env::var("ROBOT_MASSES").ok().filter(|s| !s.is_empty()).map(PathBuf::from);
    let bundle = export_model_bundle(&repo, stiff, masses.as_deref()).expect("export model");
    let mut rig = Rig::new(&bundle, cfg).expect("rig");
    if let Some(ref p) = dump_trace {
        let f = std::fs::File::create(p).expect("create trace");
        rig.trace = Some(std::io::BufWriter::new(f));
    }
    let want = |k: &str| only.as_ref().map(|v| v.iter().any(|x| x == k)).unwrap_or(true);

    for key in ["stand", "push10", "push20", "push30", "push40", "shift", "onefoot", "step", "walk"] {
        if !want(key) {
            continue;
        }
        rig.reset();
        let t0 = Instant::now();
        match key {
            "stand" => stand(&mut rig),
            "push10" => push(&mut rig, 10.0),
            "push20" => push(&mut rig, 20.0),
            "push30" => push(&mut rig, 30.0),
            "push40" => push(&mut rig, 40.0),
            "shift" => shift(&mut rig, 2.0),
            "onefoot" => onefoot(&mut rig),
            "step" => { take_step(&mut rig, 1); }
            "walk" => {
                let ws = rig.cfg.walk_steps;
                take_step(&mut rig, ws);
            }
            _ => unreachable!(),
        }
        let (z, tilt) = rig.pelvis_state();
        println!(
            "== {key}: t={:.1} s, pelvis {z:.3} m, tilt {tilt:.1} deg -> {}; energy {:.1} J (wall {:.2} s)",
            rig.md.time(),
            if rig.standing() { "STANDS" } else { "FALLS" },
            rig.total_energy(),
            t0.elapsed().as_secs_f64()
        );
    }
}

fn run_sweep(args: &[String]) {
    let mut scene = "step".to_string();
    let mut lengths = vec![0.09, 0.10, 0.11];
    let mut models = vec!["base".to_string(), "stiff".to_string()];
    let mut masses: Vec<(String, String)> = vec![("".to_string(), std::env::var("ROBOT_MASSES").unwrap_or_default())];
    let mut jobs = 6usize;
    let mut cfgs: Vec<(String, Vec<(String, String)>)> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--scene" => { scene = args[i + 1].clone(); i += 2; }
            "--lengths" => { lengths = args[i + 1].split(',').map(|s| s.parse().unwrap()).collect(); i += 2; }
            "--models" => { models = args[i + 1].split(',').map(|s| s.to_string()).collect(); i += 2; }
            "--masses" => {
                masses = args[i + 1].split(',').map(|x| {
                    let (a, b) = x.split_once('=').unwrap();
                    (a.to_string(), b.to_string())
                }).collect();
                i += 2;
            }
            "--jobs" => { jobs = args[i + 1].parse().unwrap(); i += 2; }
            s if !s.starts_with('-') => {
                let (name, rest) = s.split_once(':').unwrap_or((s, ""));
                let kvs = rest.split_whitespace().map(|kv| {
                    let (k, v) = kv.split_once('=').unwrap_or_else(|| {
                        eprintln!("bad config item '{kv}' (expected KEY=VAL)");
                        std::process::exit(2);
                    });
                    (k.to_string(), v.to_string())
                }).collect();
                cfgs.push((name.trim().to_string(), kvs));
                i += 1;
            }
            other => {
                eprintln!("unsupported sweep arg '{other}'");
                std::process::exit(2);
            }
        }
    }

    if scene != "step" && scene != "walk" {
        eprintln!("unsupported --scene '{scene}' (supported: step, walk)");
        std::process::exit(2);
    }
    for m in &models {
        if m != "base" && m != "stiff" {
            eprintln!("unsupported --models '{m}' (supported: base, stiff)");
            std::process::exit(2);
        }
    }
    for (_, kvs) in &cfgs {
        let mut probe = Config::default();
        for (k, v) in kvs {
            if let Err(e) = probe.apply_kv(k, v) {
                eprintln!("error: {e}");
                std::process::exit(2);
            }
        }
    }

    let repo = PathBuf::from(".");
    let mut bundles: Vec<(String, String, ModelBundle)> = Vec::new();
    for (mn, mp) in &masses {
        for m in &models {
            let p = if mp.is_empty() { None } else { Some(Path::new(mp.as_str())) };
            let b = export_model_bundle(&repo, m == "stiff", p).expect("export bundle");
            bundles.push((m.clone(), mn.clone(), b));
        }
    }

    let n_steps = if scene == "walk" { 4 } else { 1 };
    let mut tasks = Vec::new();
    for (ci, (_, kvs)) in cfgs.iter().enumerate() {
        for (bi, _) in bundles.iter().enumerate() {
            for (li, &len) in lengths.iter().enumerate() {
                tasks.push((ci, bi, li, len, kvs.clone()));
            }
        }
    }

    let t0 = Instant::now();
    let out_mtx: std::sync::Mutex<Vec<Option<String>>> = std::sync::Mutex::new(vec![None; tasks.len()]);
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        let tasks_ref = &tasks;
        let bundles_ref = &bundles;
        let out_ref = &out_mtx;
        let next_ref = &next;

        let workers = jobs.max(1).min(tasks.len());
        let mut handles = Vec::with_capacity(workers);
        for _ in 0..workers {
            handles.push(s.spawn(move || {
                loop {
                    let idx = next_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if idx >= tasks_ref.len() {
                        break;
                    }
                    let (_, bi, _, len, ref kvs) = tasks_ref[idx];
                    let mut cfg = Config::default();
                    cfg.step_len = len;
                    for (k, v) in kvs {
                        cfg.apply_kv(k, v).unwrap();
                    }
                    let mut rig = Rig::new(&bundles_ref[bi].2, cfg).unwrap();
                    let res = take_step(&mut rig, n_steps);
                    let cell = format!(
                        "{}{}{}:{}",
                        if res.standing { "S" } else { "F" },
                        if res.standing { "".to_string() } else { res.fell_phase.unwrap_or("-".into()) },
                        if res.timed_out { "g" } else { "" },
                        if res.errors_mm.is_empty() {
                            "-".to_string()
                        } else {
                            res.errors_mm.iter().map(|e| format!("{e:+}")).collect::<Vec<_>>().join(",")
                        }
                    );
                    out_ref.lock().unwrap()[idx] = Some(cell);
                }
            }));
        }
        for h in handles {
            h.join().unwrap();
        }
    });
    let results = out_mtx.into_inner().unwrap();

    let stride = bundles.len() * lengths.len();
    for (ci, (name, _)) in cfgs.iter().enumerate() {
        let slice = &results[ci * stride..(ci + 1) * stride];
        let n_ok = slice.iter().filter(|c| c.as_ref().unwrap().starts_with('S')).count();
        let cells: Vec<&str> = slice.iter().map(|c| c.as_deref().unwrap()).collect();
        println!("{name:12} stands {n_ok}/{stride} | {}", cells.join("  "));
    }
    println!("elapsed: {:.2} s", t0.elapsed().as_secs_f64());
}
