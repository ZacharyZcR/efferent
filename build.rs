//! With the `dds` feature: CycloneDDS type descriptors generated from idl/ by idlc, and libddsc linked.
//! CYCLONEDDS_HOME must point at a CycloneDDS 0.10 install (the version Unitree ships).

fn main() {
    #[cfg(feature = "dds")]
    cyclone::build();
}

#[cfg(feature = "dds")]
mod cyclone {
    use std::{env, path::PathBuf, process::Command};

    pub fn build() {
        let home = PathBuf::from(
            env::var("CYCLONEDDS_HOME")
                .expect("the dds feature needs CYCLONEDDS_HOME (a CycloneDDS 0.10 install)"),
        );
        let out = PathBuf::from(env::var("OUT_DIR").unwrap());
        let idl = PathBuf::from("idl/unitree.idl");
        println!("cargo:rerun-if-changed={}", idl.display());
        println!("cargo:rerun-if-env-changed=CYCLONEDDS_HOME");
        let status = Command::new(home.join("bin/idlc"))
            .env("LD_LIBRARY_PATH", home.join("lib"))
            .args(["-l", "c", "-o"])
            .arg(&out)
            .arg(&idl)
            .status()
            .expect("cannot run idlc");
        assert!(status.success(), "idlc failed");
        cc::Build::new()
            .file(out.join("unitree.c"))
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
}
