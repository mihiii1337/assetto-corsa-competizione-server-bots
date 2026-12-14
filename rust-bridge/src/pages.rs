//! Backing memory for a single offline vehicle world. The host mapping is always RW.
use crate::{
    physics_cpu::{attach_physics_pages, PhysicsCpu},
    Result, INVALID,
};
use std::{ffi::c_void, ptr, slice};
use windows_sys::Win32::System::Memory::*;

#[link(name = "unicorn", kind = "raw-dylib")]
extern "C" {
    fn uc_mem_map_ptr(
        vm: *mut c_void,
        address: u64,
        size: usize,
        perms: u32,
        ptr: *mut c_void,
    ) -> i32;
    fn uc_mem_unmap(vm: *mut c_void, address: u64, size: usize) -> i32;
}
struct Region {
    base: u64,
    size: usize,
    host: *mut c_void,
}
pub struct WorldPages {
    pub(super) vm: *mut c_void,
    pub(super) game_imports: Vec<crate::installation::Import>,
    regions: Vec<Region>,
}

fn executable_ranges(image: &[u8]) -> Result<Vec<(usize, usize)>> {
    if !image.starts_with(b"MZ") {
        return Ok(vec![]);
    }
    fn field<const N: usize>(b: &[u8], i: usize) -> Result<[u8; N]> {
        b.get(i..i.checked_add(N).ok_or(INVALID)?)
            .and_then(|b| b.try_into().ok())
            .ok_or(INVALID)
    }
    let nt = u32::from_le_bytes(field(image, 0x3c)?) as usize;
    if &field::<4>(image, nt)? != b"PE\0\0" {
        return Err(INVALID);
    }
    let count = u16::from_le_bytes(field(image, nt + 6)?) as usize;
    let optional = u16::from_le_bytes(field(image, nt + 20)?) as usize;
    let sections = nt + 24 + optional;
    let headers = image.get(sections..sections + count * 40).ok_or(INVALID)?;
    let mut ranges = Vec::new();
    for h in headers.as_chunks::<40>().0 {
        let word = |i| u32::from_le_bytes(field(h, i).unwrap()) as usize;
        if word(36) & 0x20000000 != 0 {
            let start = word(12);
            let size = word(8).max(word(16)).next_multiple_of(4096);
            let end = start + size;
            if !start.is_multiple_of(4096) || end > image.len() {
                return Err(INVALID);
            }
            if size != 0 {
                ranges.push((start, end))
            }
        }
    }
    ranges.sort_unstable();
    if ranges.windows(2).any(|p| p[0].1 > p[1].0) {
        return Err(INVALID);
    }
    Ok(ranges)
}
impl WorldPages {
    pub(super) unsafe fn allocate(&mut self, base: u64, size: usize, perms: u32) -> Result<()> {
        if size == 0
            || !size.is_multiple_of(4096)
            || !base.is_multiple_of(4096)
            || perms > 7
            || base
                .checked_add(size as u64)
                .is_none_or(|end| end > 32 << 30)
        {
            return Err(INVALID);
        }
        let host = VirtualAlloc(ptr::null(), size, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        if host.is_null() {
            return Err(INVALID);
        }
        let err = uc_mem_map_ptr(self.vm, base, size, perms, host);
        if err != 0 {
            VirtualFree(host, 0, MEM_RELEASE);
            return Err(err);
        }
        self.regions.push(Region { base, size, host });
        Ok(())
    }
    unsafe fn attach(&self, cpu: &PhysicsCpu) -> Result<()> {
        for r in &self.regions {
            let image = slice::from_raw_parts(r.host.cast::<u8>(), r.size);
            let segments = executable_ranges(image)?;
            let attach = |a: usize, b: usize, code: bool| -> Result<()> {
                if a != b {
                    crate::check(attach_physics_pages(
                        cpu,
                        r.host.byte_add(a),
                        r.base + a as u64,
                        (b - a) as u64,
                        code as i32,
                    ))?;
                }
                Ok(())
            };
            let mut cursor = 0;
            for (a, b) in segments {
                attach(cursor, a, false)?;
                attach(a, b, true)?;
                cursor = b;
            }
            attach(cursor, r.size, false)?;
        }
        Ok(())
    }
    unsafe fn close(&mut self) -> Result<()> {
        while let Some(r) = self.regions.last_mut() {
            if r.base != u64::MAX {
                crate::check(uc_mem_unmap(self.vm, r.base, r.size))?;
                r.base = u64::MAX;
            }
            if VirtualFree(r.host, 0, MEM_RELEASE) == 0 {
                return Err(INVALID);
            }
            self.regions.pop();
        }
        Ok(())
    }
}
#[no_mangle]
pub extern "C" fn bridge_pages_new(vm: *mut c_void) -> *mut WorldPages {
    if vm.is_null() {
        return ptr::null_mut();
    }
    Box::into_raw(Box::new(WorldPages {
        vm,
        game_imports: Vec::new(),
        regions: vec![],
    }))
}
#[no_mangle]
pub extern "C" fn bridge_pages_allocate(
    p: &mut WorldPages,
    base: u64,
    size: usize,
    perms: u32,
) -> i32 {
    crate::status(unsafe { p.allocate(base, size, perms) })
}
#[no_mangle]
pub extern "C" fn bridge_pages_attach(p: &WorldPages, cpu: &PhysicsCpu) -> i32 {
    crate::status(unsafe { p.attach(cpu) })
}
/// # Safety
/// Close the owning thread's physics processor before releasing the backing memory.
/// On failure the handle is still valid and close can be retried.
#[no_mangle]
pub unsafe extern "C" fn bridge_pages_close(handle: *mut WorldPages) -> i32 {
    if handle.is_null() {
        return 0;
    }
    if let Err(err) = (*handle).close() {
        return err;
    }
    drop(Box::from_raw(handle));
    0
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn maps_only_the_executable_section_and_rejects_an_invalid_extent() {
        let mut pe = vec![0; 12288];
        pe[..2].copy_from_slice(b"MZ");
        pe[0x3c] = 0x80;
        pe[0x80..0x84].copy_from_slice(b"PE\0\0");
        pe[0x86] = 1;
        let h = 0x80 + 24;
        pe[h + 8..h + 12].copy_from_slice(&160u32.to_le_bytes());
        pe[h + 12..h + 16].copy_from_slice(&4096u32.to_le_bytes());
        pe[h + 36..h + 40].copy_from_slice(&0x20000000u32.to_le_bytes());
        assert_eq!(executable_ranges(&pe), Ok(vec![(4096, 8192)]));
        assert_eq!(executable_ranges(&pe[..4096]), Err(INVALID));
        assert_eq!(executable_ranges(&[0; 32]), Ok(vec![]));
    }
}
