//! Four installed Windows C++ runtime images used by the original offline
//! vehicle factories. All pointers below are addresses in the private world.
use super::*;
pub(super) mod services;
const LIBRARIES: [&str; 4] = [
    "msvcp140.dll",
    "concrt140.dll",
    "vcruntime140.dll",
    "vcruntime140_1.dll",
];
const SERVICES: u64 = 0x28000000;
const ONCE: u64 = SERVICES + 0x1f000;
// Win64 InitOnceExecuteOnce adapter for the simulator's single thread. It
// invokes the stock callback and commits its context only on success.
const ONCE_CODE: &[u8] = &[
    0x48, 0x8b, 0x01, 0x48, 0x85, 0xc0, 0x74, 0x12, 0x4d, 0x85, 0xc9, 0x74, 0x07, 0x48, 0x83, 0xe0,
    0xfc, 0x49, 0x89, 0x01, 0xb8, 0x01, 0x00, 0x00, 0x00, 0xc3, 0x53, 0x48, 0x83, 0xec, 0x30, 0x48,
    0x89, 0xcb, 0x48, 0x89, 0xd0, 0x4c, 0x89, 0xc2, 0x4d, 0x89, 0xc8, 0x4c, 0x89, 0x44, 0x24, 0x20,
    0xff, 0xd0, 0x85, 0xc0, 0x74, 0x18, 0x48, 0x8b, 0x54, 0x24, 0x20, 0x48, 0x85, 0xd2, 0x74, 0x05,
    0x48, 0x8b, 0x12, 0xeb, 0x02, 0x31, 0xd2, 0x48, 0x83, 0xca, 0x02, 0x48, 0x89, 0x13, 0x48, 0x83,
    0xc4, 0x30, 0x5b, 0xc3,
];

fn private_service(name: &str) -> bool {
    matches!(
        name,
        "GetSystemInfo"
            | "_aligned_malloc"
            | "_aligned_free"
            | "_wfsopen"
            | "GetForegroundWindow"
            | "GetActiveWindow"
            | "GetConsoleWindow"
            | "RegOpenKeyExW"
            | "_wsetlocale"
            | "setlocale"
            | "GetModuleHandleW"
            | "DirectInput8Create"
            | "GetModuleFileNameW"
            | "LoadLibraryW"
            | "LoadLibraryExW"
            | "GetFileAttributesW"
            | "GetCurrentDirectoryW"
            | "__pctype_func"
            | "GetLocalTime"
            | "GetSystemTime"
            | "CreateMutexW"
            | "WaitForSingleObject"
            | "ReleaseMutex"
            | "CreateEventW"
            | "rand"
            | "GetProcAddress"
            | "InitializeCriticalSectionAndSpinCount"
            | "_initialize_onexit_table"
            | "_register_onexit_function"
            | "AcquireSRWLockExclusive"
            | "ReleaseSRWLockExclusive"
            | "EnterCriticalSection"
            | "LeaveCriticalSection"
            | "EncodePointer"
            | "DecodePointer"
    )
}

#[derive(Serialize)]
struct ImageInfo {
    name: &'static str,
    base: u64,
    size: usize,
}
#[derive(Serialize)]
struct CppLayout {
    images: Vec<ImageInfo>,
    services: Vec<String>,
    condition_imports: BTreeMap<String, u64>,
}
fn install(vm: &mut WorldPages) -> Result<CppLayout> {
    if vm.game_imports.is_empty() {
        return Err(INVALID);
    }
    let system = PathBuf::from(std::env::var_os("SystemRoot").ok_or(INVALID)?).join("System32");
    let g = Guest::new(vm.vm, GAME)?;
    let mut layout = CppLayout {
        images: Vec::new(),
        services: Vec::new(),
        condition_imports: BTreeMap::new(),
    };
    let mut targets: BTreeMap<&str, BTreeMap<String, u64>> = BTreeMap::new();
    let mut imports = Vec::new();
    for (i, &name) in LIBRARIES.iter().enumerate() {
        let data = fs::read(system.join(name)).map_err(|_| INVALID)?;
        let mut opts = ParseOptions::default()
            .with_parse_resources(false)
            .with_parse_tls_data(false);
        opts.parse_attribute_certificates = false;
        let pe = PE::parse_with_opts(&data, &opts).map_err(|_| INVALID)?;
        let base = 0x300000000 + (i as u64) * 0x1000000;
        let size = image(vm, &pe, &data, base)?;
        if size > 0x1000000 {
            return Err(INVALID);
        }
        let delta = base.wrapping_sub(pe.image_base);
        for block in pe.relocation_data.as_ref().ok_or(INVALID)?.blocks() {
            let block = block.map_err(|_| INVALID)?;
            for word in block.words() {
                let word = word.map_err(|_| INVALID)?;
                match word.reloc_type() {
                    0 => continue,
                    10 => {
                        let offset = block.rva as usize + usize::from(word.offset());
                        if offset + 8 > size {
                            return Err(INVALID);
                        }
                        let at = base + offset as u64;
                        g.write(at, g.read::<u64>(at)?.wrapping_add(delta))?;
                    }
                    _ => return Err(INVALID),
                }
            }
        }
        let opt = pe.header.dos_header.pe_pointer as u64 + 24;
        g.write(base + opt + 24, base)?;
        let mut exports = BTreeMap::new();
        for e in pe.exports.iter().filter(|e| e.reexport.is_none()) {
            if let Some(key) = e.name {
                if e.rva >= size {
                    return Err(INVALID);
                }
                exports.insert(key.to_owned(), base + e.rva as u64);
            }
        }
        targets.insert(name, exports);
        for imp in pe.imports.iter().filter(|imp| imp.rva != 0) {
            if imp.offset + 8 > size {
                return Err(INVALID);
            }
            imports.push(Import {
                dll: imp.dll.to_ascii_lowercase(),
                name: imp.name.to_string(),
                slot: base + imp.offset as u64,
            });
        }
        layout.images.push(ImageInfo { name, base, size });
    }
    unsafe {
        vm.allocate(SERVICES, 0x20000, 7)?;
    }
    write(vm, ONCE, ONCE_CODE)?;
    let existing = vm
        .game_imports
        .iter()
        .map(|imp| Ok((imp.name.as_str(), g.read::<u64>(imp.slot)?)))
        .collect::<Result<BTreeMap<_, _>>>()?;
    for name in [
        "InitializeConditionVariable",
        "SleepConditionVariableCS",
        "WakeAllConditionVariable",
    ] {
        if let Some(&p) = existing.get(name) {
            layout.condition_imports.insert(name.into(), p);
        }
    }
    let mut binding = |name: &str| -> Result<u64> {
        if name == "InitOnceExecuteOnce" {
            return Ok(ONCE);
        }
        if !private_service(name) {
            if let Some(&p) = existing.get(name) {
                return Ok(p);
            }
        }
        let p = SERVICES + 16 * layout.services.len() as u64;
        if p >= ONCE {
            return Err(INVALID);
        }
        g.write(p, 0xc3u8)?;
        layout.services.push(name.to_owned());
        Ok(p)
    };
    let target = |imp: &Import| {
        targets
            .get(imp.dll.as_str())
            .and_then(|m| m.get(imp.name.as_str()))
            .copied()
    };
    for imp in &imports {
        let dest = match target(imp) {
            Some(p) => p,
            None => binding(&imp.name)?,
        };
        g.write(imp.slot, dest)?;
    }
    for imp in &vm.game_imports {
        let dest = if private_service(&imp.name) {
            Some(binding(&imp.name)?)
        } else {
            target(imp)
        };
        if let Some(p) = dest {
            g.write(imp.slot, p)?;
        }
    }
    Ok(layout)
}
