//! Generates the CycloneDDS type descriptors from idl/ with idlc and links libddsc.
//! Needs CYCLONEDDS_HOME (an install of CycloneDDS 0.10.x, the version Unitree ships).
use std::{env, path::PathBuf, process::Command};

fn main() {
    let home = PathBuf::from(
        env::var("CYCLONEDDS_HOME").expect("set CYCLONEDDS_HOME to a CycloneDDS 0.10 install"),
    );
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let idl = PathBuf::from("idl/unitree_hg.idl");
    println!("cargo:rerun-if-changed={}", idl.display());
    println!("cargo:rerun-if-env-changed=CYCLONEDDS_HOME");
    let status = Command::new(home.join("bin/idlc"))
        .env("LD_LIBRARY_PATH", home.join("lib"))
        .args(["-l", "c", "-o"])
        .arg(&out)
        .arg(&idl)
        .status()
        .expect("run idlc");
    assert!(status.success(), "idlc failed");
    cc::Build::new()
        .file(out.join("unitree_hg.c"))
        .include(home.join("include"))
        .include(&out)
        .compile("unitree_idl");
    println!(
        "cargo:rustc-link-search=native={}",
        home.join("lib").display()
    );
    println!("cargo:rustc-link-lib=dylib=ddsc");
    println!(
        "cargo:rustc-link-arg=-Wl,-rpath,{}",
        home.join("lib").display()
    );
}
