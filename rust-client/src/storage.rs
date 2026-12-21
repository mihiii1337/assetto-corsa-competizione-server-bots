//! Anchor application files to the executable, even when a shortcut or a
//! headless caller starts the launcher from another working directory.
use std::{
    env, fs, io,
    path::{Path, PathBuf},
};

fn outside() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidInput,
        "Use a folder inside data next to the launcher. Do not use a link or junction.",
    )
}

/// Resolve one fixed application name. A junction can redirect Windows file
/// operations just like a symbolic link.
pub(crate) fn child(parent: &Path, name: &str) -> io::Result<PathBuf> {
    if name.is_empty() || name.contains(['/', '\\', ':']) || name.ends_with(['.', ' ']) {
        return Err(outside());
    }
    let path = parent.join(name);
    match fs::symlink_metadata(&path) {
        Ok(meta) => {
            #[cfg(windows)]
            {
                use std::os::windows::fs::MetadataExt;
                const FILE_ATTRIBUTE_REPARSE_POINT: u32 = 0x400;
                if meta.file_attributes() & FILE_ATTRIBUTE_REPARSE_POINT != 0 {
                    return Err(outside());
                }
            }
            if meta.is_symlink() {
                return Err(outside());
            }
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }
    Ok(path)
}

pub(crate) fn data_dir() -> io::Result<PathBuf> {
    let exe = env::current_exe()?;
    child(exe.parent().ok_or_else(outside)?, "data")
}

/// Existing measurement folders may come from a file picker or saved settings.
pub(crate) fn require_data_folder(folder: &Path) -> io::Result<()> {
    require_inside(&data_dir()?, folder)
}

fn require_inside(root: &Path, folder: &Path) -> io::Result<()> {
    if !folder.is_dir() || !folder.canonicalize()?.starts_with(root.canonicalize()?) {
        return Err(outside());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn use_the_executable_directory() {
        let exe = env::current_exe().unwrap();
        assert_eq!(data_dir().unwrap(), exe.parent().unwrap().join("data"));
    }

    #[test]
    fn refuse_path_components_and_streams_in_file_names() {
        let root = Path::new("data");
        for name in [
            "",
            ".",
            "..",
            ".. ",
            "../other",
            r"..\other",
            "x:y",
            r"C:\temp",
        ] {
            assert_eq!(
                child(root, name).unwrap_err().kind(),
                io::ErrorKind::InvalidInput
            );
        }
    }

    #[test]
    fn restrict_writes_to_the_selected_tree() {
        let exe = env::current_exe().unwrap();
        let root = exe.parent().unwrap();
        require_inside(root, root).unwrap();
        assert!(require_inside(root, &root.join("..")).is_err());
        assert!(require_inside(root, &exe).is_err());
    }
}
