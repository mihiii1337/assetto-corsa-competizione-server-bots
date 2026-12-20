//! Generate the notice accompanying the portable Windows application.
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    env,
    ffi::OsString,
    fs, io,
    path::{Path, PathBuf},
    process::Command,
};

#[derive(Deserialize)]
struct Metadata {
    packages: Vec<Package>,
}
#[derive(Deserialize)]
struct Package {
    id: String,
    name: String,
    version: String,
    source: Option<String>,
    license: Option<String>,
    manifest_path: PathBuf,
}
fn license_files(package: &Package) -> io::Result<Vec<PathBuf>> {
    let dir = package
        .manifest_path
        .parent()
        .ok_or_else(|| io::Error::other("Missing package directory"))?;
    let mut files = vec![];
    for entry in fs::read_dir(dir)? {
        let e = entry?;
        let name = e.file_name().to_string_lossy().to_ascii_uppercase();
        if e.file_type()?.is_file()
            && ["LICENSE", "LICENCE", "COPYING", "NOTICE"]
                .iter()
                .any(|p| name.starts_with(p))
        {
            files.push(e.path());
        }
    }
    if package.name == "epaint_default_fonts" {
        for entry in fs::read_dir(dir.join("fonts"))? {
            let e = entry?;
            if e.path()
                .extension()
                .is_some_and(|s| s.eq_ignore_ascii_case("txt"))
                && e.file_type()?.is_file()
            {
                files.push(e.path());
            }
        }
    }
    files.sort();
    Ok(files)
}
fn generate(root: &Path, dest: &Path, independent: bool) -> io::Result<()> {
    let mut packages = BTreeMap::new();
    for name in ["rust-bridge", "rust-client"] {
        // The client manifest already includes the bridge without the game feature.
        if independent && name == "rust-bridge" {
            continue;
        }
        let command = Command::new(env::var_os("CARGO").unwrap_or_else(|| OsString::from("cargo")))
            .args([
                "metadata",
                "--locked",
                "--format-version",
                "1",
                "--filter-platform",
                "x86_64-pc-windows-msvc",
                "--manifest-path",
            ])
            .arg(root.join(name).join("Cargo.toml"))
            .output()?;
        if !command.status.success() {
            return Err(io::Error::other(
                String::from_utf8_lossy(&command.stderr).into_owned(),
            ));
        }
        for p in serde_json::from_slice::<Metadata>(&command.stdout)?.packages {
            if p.source.is_some() {
                packages.insert((p.name.clone(), p.version.clone(), p.id.clone()), p);
            }
        }
    }
    let mut lines = vec!["Third-party notices".to_owned(), String::new()];
    if !independent {
        lines.extend([
            "Unicorn Engine 2.1.4 (Windows x64) | See engine/UNICORN-COPYING.txt".to_owned(),
            "Upstream source: https://github.com/unicorn-engine/unicorn/tree/2.1.4".to_owned(),
            String::new(),
        ]);
    }
    let mut notices: Vec<(String, Vec<String>)> = vec![];
    let mut known = BTreeMap::new();
    for p in packages.values() {
        let id = format!("{} {}", p.name, p.version);
        lines.push(format!(
            "{id} | {}",
            p.license.as_deref().unwrap_or("See accompanying notices")
        ));
        for file in license_files(p)? {
            let raw = fs::read(&file)?;
            let text = String::from_utf8_lossy(raw.strip_prefix(&[239, 187, 191]).unwrap_or(&raw))
                .replace("\r\n", "\n");
            let body = text.trim();
            if body.is_empty() {
                continue;
            }
            let index = *known.entry(body.to_owned()).or_insert_with(|| {
                notices.push((body.to_owned(), vec![]));
                notices.len() - 1
            });
            notices[index].1.push(format!(
                "{id} / {}",
                file.file_name().unwrap().to_string_lossy()
            ));
        }
    }
    for (body, owners) in notices {
        lines.extend([String::new(), "-".repeat(72)]);
        lines.extend(owners);
        lines.extend([String::new(), body]);
    }
    lines.push(String::new());
    fs::write(dest, lines.join("\n"))
}
fn main() -> io::Result<()> {
    let mut args = env::args_os().skip(1).peekable();
    let destination = args
        .next()
        .map(PathBuf::from)
        .ok_or_else(|| io::Error::other("Expected the notice destination"))?;
    let independent = args.next_if(|a| a == "--independent").is_some();
    if args.next().is_some() {
        return Err(io::Error::other("Expected one destination"));
    }
    generate(
        Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap(),
        &destination,
        independent,
    )
}
