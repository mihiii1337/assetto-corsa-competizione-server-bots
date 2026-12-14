//! Scratch and C allocation bookkeeping for one mapped simulation world.
use super::{check, uc_mem_write, Result, INVALID};
use std::{collections::HashMap, ffi::c_void};

type Key = (u64, u64);
struct Allocation {
    size: u64,
    key: Key,
}
pub struct Heap {
    next: u64,
    end: u64,
    overflow: u64,
    limit: u64,
    active: HashMap<u64, Allocation>,
    free: HashMap<Key, Vec<u64>>,
}
impl Heap {
    fn new(start: u64, size: u64, overflow: u64, extra: u64) -> Option<Self> {
        let end = start.checked_add(size)?;
        let limit = overflow.checked_add(extra)?;
        if start == 0 || size == 0 || extra == 0 || overflow < end {
            return None;
        }
        Some(Self {
            next: start,
            end,
            overflow,
            limit,
            active: HashMap::new(),
            free: HashMap::new(),
        })
    }
    fn reserve(&mut self, bytes: u64, align: u64) -> Result<(u64, u64, bool)> {
        let size = bytes.max(1);
        let align = align.max(32);
        if !align.is_power_of_two() {
            return Err(INVALID);
        }
        let stride = size.checked_add(31).ok_or(INVALID)? & !31;
        let key = (stride, align);
        let recycled = self.free.get_mut(&key).and_then(Vec::pop);
        let address = if let Some(p) = recycled {
            p
        } else {
            let aligned = |v: u64| {
                v.checked_add(align - 1)
                    .map(|n| n & !(align - 1))
                    .ok_or(INVALID)
            };
            let mut p = aligned(self.next)?;
            if self.next < self.overflow && p.checked_add(stride).ok_or(INVALID)? > self.end {
                p = aligned(self.overflow)?;
            }
            let end = p.checked_add(stride).ok_or(INVALID)?;
            if end > self.limit {
                return Err(INVALID);
            }
            self.next = end;
            p
        };
        self.active.insert(address, Allocation { size, key });
        Ok((address, stride, recycled.is_some()))
    }
    fn release(&mut self, p: u64) -> Result<()> {
        if p != 0 {
            let entry = self.active.remove(&p).ok_or(INVALID)?;
            self.free.entry(entry.key).or_default().push(p);
        }
        Ok(())
    }
}
#[no_mangle]
pub extern "C" fn bridge_heap_create(
    start: u64,
    size: u64,
    overflow: u64,
    extra: u64,
) -> *mut Heap {
    Heap::new(start, size, overflow, extra)
        .map_or(std::ptr::null_mut(), |h| Box::into_raw(Box::new(h)))
}
/// # Safety
/// Consume a live handle returned by `bridge_heap_create` exactly once.
#[no_mangle]
pub unsafe extern "C" fn bridge_heap_free(h: *mut Heap) {
    if !h.is_null() {
        drop(Box::from_raw(h));
    }
}

#[no_mangle]
pub extern "C" fn bridge_heap_release(h: &mut Heap, address: u64) -> i32 {
    super::status(h.release(address))
}
#[no_mangle]
pub extern "C" fn bridge_heap_size(h: &Heap, address: u64) -> u64 {
    h.active.get(&address).map_or(0, |a| a.size)
}
/// # Safety
/// `vm` owns the two mapped data regions provided when this heap was created.
#[no_mangle]
pub unsafe extern "C" fn bridge_heap_alloc(
    h: &mut Heap,
    vm: *mut c_void,
    bytes: u64,
    align: u64,
    clear: u8,
) -> u64 {
    if vm.is_null() {
        return 0;
    }
    let Ok((p, len, reused)) = h.reserve(bytes, align) else {
        return 0;
    };
    if clear != 0 && reused {
        static ZERO: [u8; 16384] = [0; 16384];
        let mut done = 0;
        while done < len {
            let size = (len - done).min(ZERO.len() as u64);
            if check(uc_mem_write(
                vm,
                p + done,
                ZERO.as_ptr().cast(),
                size as usize,
            ))
            .is_err()
            {
                let _ = h.release(p);
                return 0;
            }
            done += size;
        }
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn matches_reference_reuse_alignment_and_second_region() {
        let mut h = Heap::new(0x1000, 96, 0x3000, 128).unwrap();
        assert_eq!(h.reserve(0, 0), Ok((0x1000, 32, false)));
        assert_eq!(h.reserve(33, 32), Ok((0x1020, 64, false)));
        assert_eq!(h.reserve(7, 64), Ok((0x3000, 32, false)));
        h.release(0x1020).unwrap();
        assert!(h.release(0x1020).is_err());
        assert_eq!(h.reserve(50, 32), Ok((0x1020, 64, true)));
        assert_eq!(bridge_heap_size(&h, 0x1020), 50);
        assert!(h.reserve(2048, 32).is_err());
        assert!(h.reserve(u64::MAX, 32).is_err());
        assert_eq!(h.reserve(5, 64), Ok((0x3040, 32, false)));
    }
}
