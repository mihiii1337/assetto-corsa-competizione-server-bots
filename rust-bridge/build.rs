//! Compile the project's simulator adapters from Rust, without a runtime lookup.
use std::{env, fs, path::PathBuf, process::Command};

fn main() {
    if !cfg!(feature = "game") {
        return;
    }
    println!("cargo:rerun-if-changed=../rust-guest/approach.rs");
    println!("cargo:rerun-if-changed=../rust-guest/spacing.rs");
    println!("cargo:rerun-if-changed=../rust-guest/traffic_spacing.rs");
    let rustc = env::var_os("RUSTC").expect("rustc");
    let target = env::var("TARGET").expect("Cargo target");
    assert_eq!(
        target, "x86_64-pc-windows-msvc",
        "Requires the Windows x64 simulator ABI"
    );
    let sysroot = Command::new(&rustc)
        .args(["--print", "sysroot"])
        .output()
        .expect("Rust sysroot");
    assert!(sysroot.status.success());
    let lld = PathBuf::from(std::str::from_utf8(&sysroot.stdout).unwrap().trim())
        .join("lib/rustlib")
        .join(env::var("HOST").unwrap())
        .join("bin/rust-lld.exe");
    let dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    for (module, base) in [("field", "0x26a000000"), ("race", "0x26c000000")] {
        let src = format!("../rust-guest/{module}.rs");
        let exports = format!("../rust-guest/{module}.exports");
        println!("cargo:rerun-if-changed={src}");
        println!("cargo:rerun-if-changed={exports}");
        let object = dir.join(format!("{module}.obj"));
        let built = Command::new(&rustc)
            .args([
                "--crate-type",
                "lib",
                "--edition",
                "2021",
                "--target",
                &target,
                "-O",
                "-C",
                "panic=abort",
                "--emit=obj",
                "-o",
            ])
            .arg(&object)
            .arg(src)
            .status()
            .expect("Rust guest compilation");
        assert!(built.success(), "Failed to compile {module}");
        let entries = fs::read_to_string(exports).unwrap();
        let linked = Command::new(&lld)
            .args([
                "-flavor",
                "link",
                "/machine:x64",
                "/dll",
                "/noentry",
                "/nodefaultlib",
                "/fixed",
                "/opt:ref",
                "/timestamp:0",
            ])
            .arg(format!("/base:{base}"))
            .arg(format!(
                "/out:{}",
                dir.join(format!("{module}.dll")).display()
            ))
            .args(entries.split_whitespace().map(|s| format!("/export:{s}")))
            .arg(&object)
            .status()
            .expect("Rust guest link");
        assert!(linked.success(), "Failed to link {module}");
    }
}
