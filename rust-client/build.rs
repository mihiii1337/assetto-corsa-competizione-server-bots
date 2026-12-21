fn main() {
    println!("cargo:rerun-if-env-changed=SERVER_BOTS_LAYOUT_PACK");
    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap()).join("layouts.bin");
    if let Some(path) = std::env::var_os("SERVER_BOTS_LAYOUT_PACK") {
        let path = std::path::PathBuf::from(path);
        assert!(
            path.is_absolute(),
            "Use an absolute path to the compiled circuit pack."
        );
        println!("cargo:rerun-if-changed={}", path.display());
        let pack = std::fs::read(path).expect("read the compiled circuit pack");
        assert!(
            pack.starts_with(b"SBRD\x01\0\0\0") && pack.len() <= 52 * 1024 * 1024,
            "Invalid circuit pack."
        );
        std::fs::write(out, pack).unwrap();
    } else {
        std::fs::write(out, []).unwrap();
    }
    println!("cargo:rerun-if-env-changed=SERVER_BOTS_LOCAL_PACK");
    if let Some(path) = std::env::var_os("SERVER_BOTS_LOCAL_PACK") {
        let path = std::path::PathBuf::from(path);
        assert!(
            path.is_absolute() && path.is_file(),
            "Use an absolute path to a local reference pack."
        );
        println!("cargo:rerun-if-changed={}", path.display());
        println!("cargo:rustc-env=LOCAL_REFERENCE_FILE={}", path.display());
    } else {
        let empty =
            std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap()).join("empty.bin");
        std::fs::write(&empty, []).unwrap();
        println!("cargo:rustc-env=LOCAL_REFERENCE_FILE={}", empty.display());
    }
    println!("cargo:rerun-if-changed=assets/app.ico");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        winresource::WindowsResource::new()
            .set_icon("assets/app.ico")
            .set("ProductName", "Assetto Corsa Competizione Server Bots")
            .set("FileDescription", "Server Bots session manager")
            .compile()
            .expect("embed the Windows application icon");
    }
}
