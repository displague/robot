use std::env;
use std::path::PathBuf;
use std::process::Command;

fn find_mujoco_dir() -> PathBuf {
    if let Ok(p) = env::var("MUJOCO_PY_DIR") {
        return PathBuf::from(p);
    }
    for py in ["python3", "python"] {
        if let Ok(out) = Command::new(py)
            .args(["-c", "import mujoco, os; print(os.path.dirname(mujoco.__file__))"])
            .output()
        {
            if out.status.success() {
                let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                if !s.is_empty() {
                    return PathBuf::from(s);
                }
            }
        }
    }
    panic!("Could not locate Python mujoco package; set MUJOCO_PY_DIR or ensure python3 has mujoco installed");
}

fn main() {
    println!("cargo:rerun-if-changed=src/mj_shim.c");
    println!("cargo:rerun-if-env-changed=MUJOCO_PY_DIR");

    let mj_dir = find_mujoco_dir();
    let inc_dir = mj_dir.join("include");
    let lib_so = std::fs::read_dir(&mj_dir)
        .expect("read mujoco dir")
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .find(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .map(|n| n.starts_with("libmujoco.so"))
                .unwrap_or(false)
        })
        .expect("libmujoco.so* not found in mujoco package dir");

    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    let obj = out_dir.join("mj_shim.o");
    let lib = out_dir.join("libmj_shim.a");

    let status = Command::new("cc")
        .args(["-O3", "-fPIC", "-c", "src/mj_shim.c", "-I"])
        .arg(&inc_dir)
        .arg("-o")
        .arg(&obj)
        .status()
        .expect("run cc");
    assert!(status.success(), "cc failed compiling src/mj_shim.c");

    let status = Command::new("ar")
        .args(["rcs"])
        .arg(&lib)
        .arg(&obj)
        .status()
        .expect("run ar");
    assert!(status.success(), "ar failed");

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=mj_shim");
    println!("cargo:rustc-link-arg={}", lib_so.display());
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", mj_dir.display());
}
