pub mod config;
pub mod mj;
pub mod rig;
pub mod scenarios;

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use crate::config::Config;
    use crate::rig::{export_model_bundle, Rig};
    use crate::scenarios::{stand, push, take_step};

    #[test]
    fn stand_and_push30_match_python() {
        let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let bundle = export_model_bundle(&repo, false, None).expect("export bundle");
        let mut rig = Rig::new(&bundle, Config::default()).expect("rig");
        stand(&mut rig);
        assert!(rig.standing(), "stand should stand");
        let (z, tilt) = rig.pelvis_state();
        assert!((z - 0.92).abs() < 0.05, "pelvis z={z}");
        assert!(tilt < 10.0, "tilt={tilt}");

        rig.reset();
        push(&mut rig, 30.0);
        assert!(rig.standing(), "push30 should stand");
    }

    #[test]
    fn step_default_and_held_stand() {
        let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let bundle = export_model_bundle(&repo, false, None).expect("export bundle");
        let mut rig = Rig::new(&bundle, Config::default()).expect("rig");
        let res = take_step(&mut rig, 1);
        assert!(res.standing, "step default should stand, fell={:?}", res.fell_phase);
        assert!(!res.timed_out);
        assert!(res.errors_mm.iter().all(|e| e.abs() <= 5), "errs={:?}", res.errors_mm);

        let mut cfg = Config::default();
        cfg.noslip = 5;
        let mut rig2 = Rig::new(&bundle, cfg).expect("rig noslip");
        let res2 = take_step(&mut rig2, 1);
        assert!(res2.standing, "step held should stand, fell={:?}", res2.fell_phase);
    }

    #[test]
    fn walk_default_stands() {
        let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let bundle = export_model_bundle(&repo, false, None).expect("export bundle");
        let mut rig = Rig::new(&bundle, Config::default()).expect("rig");
        let ws = rig.cfg.walk_steps;
        let res = take_step(&mut rig, ws);
        assert!(res.standing, "walk default should stand, fell={:?}", res.fell_phase);
        assert!(!res.timed_out);
        assert!(res.errors_mm.iter().all(|e| e.abs() <= 6), "errs={:?}", res.errors_mm);
    }
}
