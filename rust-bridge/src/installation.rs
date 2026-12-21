//! Read the supported installed game and Windows CRT as data for an isolated
//! numerical world. No image is loaded into the application's executable space.
use crate::{check, pages::WorldPages, status, uc_mem_write, Guest, Result, INVALID};
use goblin::pe::{options::ParseOptions, PE};
use serde::Serialize;
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    ffi::OsString,
    fs,
    os::windows::ffi::OsStringExt,
    path::{Path, PathBuf},
    slice,
};

pub(crate) const GAME_HASH: &str =
    "2b2679c269ad710f61ac5c0fe84439799f770c79535378bc98983268c1f937e0";
pub(super) const GAME: u64 = 0x140000000;
const BASE_SERVICE: u64 = 0x21000000;
const MEM: u64 = 0x22000000;
const STACK: u64 = 0x23000000;
const TEB: u64 = MEM + 0x1000;
mod cpp;
mod simulator;
pub use simulator::worker::drive;
pub(super) struct Import {
    dll: String,
    name: String,
    slot: u64,
}
#[derive(Serialize)]
pub(super) struct Layout {
    game_base: u64,
    game_size: usize,
    crt_base: u64,
    crt_size: usize,
    powf: u64,
    pub(super) services: Vec<String>,
}
fn write(vm: &WorldPages, address: u64, bytes: &[u8]) -> Result<()> {
    if bytes.is_empty() {
        return Ok(());
    }
    unsafe {
        check(uc_mem_write(
            vm.vm,
            address,
            bytes.as_ptr().cast(),
            bytes.len(),
        ))
    }
}
fn image(vm: &mut WorldPages, pe: &PE<'_>, file: &[u8], base: u64) -> Result<usize> {
    let hdr = &pe
        .header
        .optional_header
        .as_ref()
        .ok_or(INVALID)?
        .windows_fields;
    let size = hdr.size_of_image as usize;
    if !pe.is_64 || size == 0 || size > 512 * 1024 * 1024 {
        return Err(INVALID);
    }
    unsafe {
        vm.allocate(base, size.next_multiple_of(4096), 7)?;
    }
    write(
        vm,
        base,
        file.get(..hdr.size_of_headers as usize).ok_or(INVALID)?,
    )?;
    for s in &pe.sections {
        let len = s.size_of_raw_data as usize;
        let src = s.pointer_to_raw_data as usize;
        let dest = s.virtual_address as usize;
        if dest + len > size {
            return Err(INVALID);
        }
        write(
            vm,
            base + dest as u64,
            file.get(src..src + len).ok_or(INVALID)?,
        )?;
    }
    Ok(size)
}
pub(super) fn load(vm: &mut WorldPages, path: &Path) -> Result<Layout> {
    if !path
        .file_name()
        .is_some_and(|s| s.eq_ignore_ascii_case("AC2-Win64-Shipping.exe"))
    {
        return Err(INVALID);
    }
    let game_file = fs::read(path).map_err(|_| INVALID)?;
    if format!("{:x}", Sha256::digest(&game_file)) != GAME_HASH {
        return Err(INVALID);
    }
    let crt_file = fs::read(
        PathBuf::from(std::env::var_os("SystemRoot").ok_or(INVALID)?).join("System32/ucrtbase.dll"),
    )
    .map_err(|_| INVALID)?;
    let mut opts = ParseOptions::default().with_parse_resources(false);
    opts.parse_attribute_certificates = false;
    let game = PE::parse_with_opts(&game_file, &opts).map_err(|_| INVALID)?;
    let crt = PE::parse_with_opts(
        &crt_file,
        &opts.with_parse_tls_data(false).with_parse_imports(false),
    )
    .map_err(|_| INVALID)?;
    if game.image_base != GAME || crt.image_base == 0 {
        return Err(INVALID);
    }
    let g = Guest::new(vm.vm, GAME)?;
    let game_size = image(vm, &game, &game_file, GAME)?;
    let crt_size = image(vm, &crt, &crt_file, crt.image_base)?;
    let exports: BTreeMap<&str, u64> = crt
        .exports
        .iter()
        .filter(|e| e.reexport.is_none())
        .filter_map(|e| e.name.map(|name| (name, crt.image_base + e.rva as u64)))
        .collect();
    let powf = *exports.get("powf").ok_or(INVALID)?;
    for (address, size) in [
        (BASE_SERVICE, 0x10000),
        (MEM, 0x200000),
        (STACK, 0x200000),
        (0x24000000, 0x1000),
        (0x26000000, 0x2000000),
        (0x90000000, 0x8000000),
    ] {
        unsafe {
            vm.allocate(address, size, 7)?;
        }
    }
    g.write(TEB + 8, [STACK + 0x200000, STACK])?;
    let tls = game.tls_data.as_ref().ok_or(INVALID)?;
    let slot = g.read::<u32>(tls.image_tls_directory.address_of_index)?;
    if slot >= 512 {
        return Err(INVALID);
    }
    g.write(TEB + 0x58, MEM + 0x2000)?;
    g.write(MEM + 0x2000 + 8 * u64::from(slot), MEM + 0x3000)?;
    let data = tls.raw_data.ok_or(INVALID)?;
    if data.len() > 0x13000 {
        return Err(INVALID);
    }
    write(vm, MEM + 0x3000, data)?;
    g.reg(251, &TEB)?;
    let mut services = Vec::new();
    for imp in &game.imports {
        // Preserve the established offline service table numbering. The reference
        // reader assigns slots to ordinal imports from these two system libraries.
        // Their entries carry no host capability and cannot open OS sockets.
        if imp.rva == 0
            && !["WS2_32.dll", "OLEAUT32.dll"]
                .iter()
                .any(|dll| imp.dll.eq_ignore_ascii_case(dll))
        {
            continue;
        }
        let name = imp.name.as_ref();
        let use_crt = imp.dll.contains("crt-math")
            || matches!(
                name,
                "strncmp"
                    | "strcmp"
                    | "strlen"
                    | "memcmp"
                    | "memchr"
                    | "strchr"
                    | "strrchr"
                    | "strncpy"
                    | "strcpy"
                    | "__stdio_common_vsprintf"
            );
        let slot = GAME + imp.offset as u64;
        if imp.rva != 0 {
            vm.game_imports.push(Import {
                dll: imp.dll.to_ascii_lowercase(),
                name: name.to_owned(),
                slot,
            });
        }
        if use_crt {
            if let Some(&native) = exports.get(name) {
                g.write(slot, native)?;
                continue;
            }
        }
        let addr = BASE_SERVICE + 16 * services.len() as u64;
        if addr >= BASE_SERVICE + 0xff00 {
            return Err(INVALID);
        }
        g.write(addr, 0xc3u8)?;
        g.write(slot, addr)?;
        services.push(if imp.rva == 0 {
            format!("{}!#{}", imp.dll, imp.ordinal)
        } else {
            name.to_owned()
        });
    }
    let object = MEM + 0x16000;
    let table = MEM + 0x17000;
    g.write(GAME + 0x122e5b6 + 0x3e19ea2, object)?;
    g.write(object, table)?;
    for (offset, name) in [(0x10, "ue_malloc"), (0x30, "ue_free")] {
        let service = BASE_SERVICE + 16 * services.len() as u64;
        if service >= BASE_SERVICE + 0xff00 {
            return Err(INVALID);
        }
        g.write(table + offset, service)?;
        g.write(service, 0xc3u8)?;
        services.push(name.into());
    }
    Ok(Layout {
        game_base: GAME,
        game_size,
        crt_base: crt.image_base,
        crt_size,
        powf,
        services,
    })
}
/// # Safety
/// The existing pages must belong to a fresh simulator. On failure discard the
/// entire world. The output is UTF-8 metadata and never contains image bytes.
#[no_mangle]
pub unsafe extern "C" fn bridge_installed_images(
    vm: &mut WorldPages,
    path: *const u16,
    n: usize,
    out: *mut u8,
    capacity: usize,
    written: &mut usize,
) -> i32 {
    status((|| {
        if path.is_null() || out.is_null() || !(1..=32767).contains(&n) {
            return Err(INVALID);
        }
        let path = PathBuf::from(OsString::from_wide(slice::from_raw_parts(path, n)));
        let layout = load(vm, &path)?;
        let bytes = serde_json::to_vec(&layout).map_err(|_| INVALID)?;
        if bytes.len() > capacity {
            return Err(INVALID);
        }
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), out, bytes.len());
        *written = bytes.len();
        Ok(())
    })())
}

#[cfg(test)]
mod tests {
    use super::simulator::Simulator;
    use super::*;

    // The executable running this test links no interpreter. Require an explicit
    // installed game so CI need not carry commercial fixtures.
    #[test]
    #[ignore = "requires the installed game and its private Misano scene"]
    fn cold_misano_builds_original_drivers_from_the_local_cache() {
        let reference = cold_misano_field(false);
        let accelerated = cold_misano_field(true);
        assert_eq!(
            reference, accelerated,
            "all eight cars must reproduce the reference field"
        );
    }
    fn cold_misano_field(accelerated: bool) -> [u8; 32] {
        let game = PathBuf::from(std::env::var_os("ACC_BOT_TEST_GAME").unwrap());
        let cache = PathBuf::from(std::env::var_os("ACC_BOT_TEST_SCENE").unwrap());
        let mut world = Simulator::open(&game).expect("installed engine and Misano track");
        world
            .scene(&cache)
            .expect("original spline, pit, surfaces, weather and brakes");
        for id in [1, 2, 3, 4, 5, 6, 7, 8] {
            world
                .construct_driver(id)
                .unwrap_or_else(|e| panic!("original car and driver for entry {id}: {e}"));
        }
        assert!(world.construct_driver(1).is_err());
        let file = PathBuf::from(
            std::env::var_os("ACC_BOT_TEST_CHECKPOINT")
                .expect("Set ACC_BOT_TEST_CHECKPOINT to the Misano qualifying save"),
        );
        world.restore_field(&file).unwrap_or_else(|e| {
            panic!(
                "restoring the field and its bodies: {e}, pc {}",
                world.stopped_at()
            )
        });
        if accelerated {
            world
                .accelerate()
                .expect("Rust field and Windows physics processor");
        }
        world
            .timing(&file)
            .expect("validate the official sector lines and physical road materials");
        let mut before = Vec::new();
        for id in 1..=8 {
            before.push(world.position(id).unwrap());
        }
        let mut trace = Sha256::new();
        for tick in 1..=20 {
            world.step().unwrap_or_else(|e| {
                panic!(
                    "original eight-car solver step {tick}: {e}, pc {}",
                    world.stopped_at()
                )
            });
            for id in 1..=8 {
                let pos = world.position(id).unwrap();
                for value in pos {
                    trace.update(value.to_le_bytes());
                }
                if tick % 4 == 0 {
                    let mut crossings = [crate::clock::Crossing::default(); 3];
                    let mut location = 0;
                    let n = world
                        .timing_sample(id, &mut crossings, &mut location)
                        .unwrap();
                    assert!(n <= 3 && location <= 2);
                    trace.update([location as u8, n as u8]);
                    assert!(world
                        .timing_sample(id, &mut crossings, &mut location)
                        .is_err());
                    let packet = world
                        .motion(id, 2, id as u16, tick as u8, tick * 5 / 2)
                        .unwrap();
                    for (axis, actual) in pos.iter().enumerate() {
                        let start = 10 + axis * 4;
                        let wire = f32::from_le_bytes(packet[start..start + 4].try_into().unwrap());
                        assert!((f64::from(wire) - actual).abs() < 0.001);
                    }
                    trace.update(packet);
                }
            }
        }
        let mut moved = 0;
        for (i, old) in before.into_iter().enumerate() {
            let new = world.position(i as i32 + 1).unwrap();
            assert!(new.iter().all(|v| v.is_finite()));
            let distance = (old[0] - new[0])
                .hypot(old[1] - new[1])
                .hypot(old[2] - new[2]);
            if distance > 0.05 {
                moved += 1;
            }
        }
        assert!(
            moved > 0,
            "the rolling qualifying reference must have moving vehicles"
        );
        trace.finalize().into()
    }
    #[test]
    #[ignore = "requires an installed supported game and the numerical emulator DLL"]
    fn cold_garage_starts_from_assigned_slots() {
        let game = PathBuf::from(std::env::var_os("ACC_BOT_TEST_GAME").unwrap());
        let cache = PathBuf::from(std::env::var_os("ACC_BOT_TEST_SCENE").unwrap());
        let file = PathBuf::from(
            std::env::var_os("ACC_BOT_TEST_GARAGE").expect("Stationary Misano qualifying save"),
        );
        let save = crate::checkpoint_json::game_json(&crate::reference_files::read(&file).unwrap())
            .unwrap();
        let mut world = Simulator::open(&game).unwrap();
        world.scene(&cache).unwrap();
        for id in [1, 2] {
            world.construct_driver(id).unwrap();
        }
        let slots = BTreeMap::from([(1, 25usize), (2, 2)]);
        world
            .restore_session(&file, Some(&slots))
            .expect("The two original cars restore into the server's slots");
        let distance =
            |a: [f64; 3], b: [f64; 3]| (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2]);
        let mut before = vec![];
        for (&id, &slot) in &slots {
            let expected = crate::garage::position(&save["cars"][slot - 1]["body"]).unwrap();
            let actual = world.position(id).unwrap();
            assert!(distance(actual, expected) < 0.001);
            before.push(actual);
        }
        world.accelerate().unwrap();
        world.set_member(2, false).unwrap();
        assert!(world.depart(2).is_err());
        world.depart(1).unwrap();
        assert!(world.depart(1).is_err());
        for _ in 0..3200 {
            world.step().unwrap();
        }
        assert!(
            distance(before[0], world.position(1).unwrap()) > 2.0,
            "released car should leave its box"
        );
        assert!(
            before[1] == world.position(2).unwrap(),
            "second car should stay in its assigned box"
        );
        world.set_member(2, true).unwrap();
        world.depart(2).unwrap();
        // Keep the live cars and physics world across the qualifying-to-race change.
        let dir = file.parent().unwrap().parent().unwrap().join("race-start");
        world.open_grid(&dir).unwrap();
        assert!(world.place_on_grid(1, 0).is_err());
        world.place_on_grid(1, 25).unwrap();
        assert!(world.place_on_grid(2, 25).is_err());
        world.place_on_grid(2, 1).unwrap();
        let poles = [world.position(1).unwrap(), world.position(2).unwrap()];
        assert!(distance(poles[0], poles[1]) > 20.);
        world.start_phase(1, 1000., 0.8).unwrap();
        world.start_phase(2, 2000., 0.8).unwrap();
        for _ in 0..40 {
            world.step().unwrap();
        }
        world.start_phase(3, 20000., 0.8).unwrap();
        world.start_phase(3, 30000., 0.99).unwrap();
        world.start_phase(4, 31000., 0.99).unwrap();
        for _ in 0..2400 {
            world.step().unwrap();
        }
        for (id, p) in [1, 2].into_iter().zip(poles) {
            assert!(
                distance(world.position(id).unwrap(), p) > 1.,
                "original driver {id} should move after green"
            );
        }
        let other = world.position(2).unwrap();
        world.end_grid().unwrap();
        world.end_grid().unwrap();
        world.set_member(1, false).unwrap();
        assert!(world.park(1, 0).is_err());
        world.park(1, 18).unwrap();
        let box18 = crate::garage::position(&save["cars"][17]["body"]).unwrap();
        assert!(distance(world.position(1).unwrap(), box18) < 0.001);
        assert_eq!(world.position(2).unwrap(), other);
        world.set_member(1, true).unwrap();
        world.depart(1).unwrap();
    }
    #[test]
    #[ignore = "requires an installed supported game and the numerical emulator DLL"]
    fn cold_world_advances_the_installed_solver_without_python() {
        let path =
            PathBuf::from(std::env::var_os("ACC_BOT_TEST_GAME").expect("Set ACC_BOT_TEST_GAME"));
        {
            let world_owner = Simulator::open(&path).unwrap();
            let g = &world_owner.g;
            let call = |rva, ints: &[u64], fp: &[f64]| {
                if let Err(e) = g.call_limited(GAME + rva, ints, fp, &[], 10_000_000) {
                    let pc = g.reg_bits(crate::RIP).unwrap();
                    panic!("Original solver call {rva:x} stopped at {pc:x}, error {e}");
                }
                g.reg_bits(35).unwrap()
            };
            let world = call(0x38d1040, &[], &[]);
            let body = call(0x38cf990, &[world], &[]);
            assert!(world != 0 && body != 0);
            call(0x38d1320, &[world], &[0.; 3]);
            call(0x38d0630, &[body], &[-2., 0., 0.]);
            call(0x38d0560, &[body], &[3., 0., 0.]);
            for _ in 0..20 {
                assert_eq!(call(0x38d1220, &[world], &[0.0025]), 1);
            }
            let p = g.read::<[f64; 3]>(call(0x38d0000, &[body], &[])).unwrap();
            assert!(
                (p[0] + 1.85).abs() < 1e-8 && p[1] == 0. && p[2] == 0.,
                "{p:?}"
            );
            drop(world_owner);
        }
    }
}
