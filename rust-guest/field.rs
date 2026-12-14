//! Device-free services of the private original-physics field. All globals have one guest-vCPU owner.
#![no_std]
use core::ptr::{self, addr_of_mut};
#[no_mangle]
pub static _fltused: i32 = 0;
type Tls = unsafe extern "C" fn(u32) -> u64;
type Power = unsafe extern "C" fn(f32, f32) -> f32;
type Allocate = unsafe extern "C" fn(usize, u64, u32) -> usize;
type Free = unsafe extern "C" fn(usize, usize);
type Controls = unsafe extern "C" fn(usize, usize, f64, usize);
type Counter = unsafe extern "C" fn(*mut u64) -> i32;
#[no_mangle]
pub static mut field_tls_id: u32 = 0;
#[no_mangle]
pub static mut field_tls_value: u64 = 0;
#[no_mangle]
pub static mut field_previous_tls: Option<Tls> = None;
#[no_mangle]
pub extern "C" fn field_key_state(_: i32) -> i16 {
    0
}
#[no_mangle]
pub unsafe extern "C" fn field_get_tls(key: u32) -> u64 {
    if key == field_tls_id {
        field_tls_value
    } else {
        field_previous_tls.unwrap_unchecked()(key)
    }
}
#[no_mangle]
pub static mut field_guest_pow: Option<Power> = None;
#[no_mangle]
pub static mut field_host_pow: Option<Power> = None;
#[no_mangle]
pub static mut field_power_counts: [u64; 3] = [0; 3];
#[no_mangle]
pub static mut field_power_examples: [[f32; 2]; 64] = [[0.; 2]; 64];
#[no_mangle]
pub unsafe extern "C" fn field_pow(x: f32, y: f32) -> f32 {
    field_power_counts[0] += 1;
    let exp = ((x.to_bits() >> 23) & 255) as i32 - 127;
    let ordinary = if x > 0. && (-126..=127).contains(&exp) {
        f64::from(exp) * f64::from(y) >= -125. && f64::from(exp + 1) * f64::from(y) <= 126.
    } else {
        x == 0. && y > 0. && y < 1e30
    };
    if ordinary {
        return field_guest_pow.unwrap_unchecked()(x, y);
    }
    let idx = field_power_counts[1];
    field_power_counts[1] += 1;
    if idx < 64 || idx.is_multiple_of(4096) {
        let slot = if idx < 64 { idx } else { idx / 4096 % 64 };
        field_power_examples[slot as usize] = [x, y];
    }
    field_host_pow.unwrap_unchecked()(x, y)
}

const TABLE: usize = 16384;
const BUCKETS: usize = 4096;
#[derive(Copy, Clone)]
#[repr(C)]
pub struct Block {
    address: usize,
    bucket: u32,
    next: u32,
    available: u32,
    reserved: u32,
}
const EMPTY: Block = Block {
    address: 0,
    bucket: 0,
    next: 0,
    available: 0,
    reserved: 0,
};
#[no_mangle]
pub static mut field_blocks: [Block; TABLE] = [EMPTY; TABLE];
static mut HEADS: [u32; BUCKETS] = [0; BUCKETS];
#[no_mangle]
pub static mut field_previous_alloc: Option<Allocate> = None;
#[no_mangle]
pub static mut field_previous_free: Option<Free> = None;
#[no_mangle]
pub static mut field_cache_hits: u64 = 0;
#[no_mangle]
pub static mut field_cache_error: u32 = 0;
#[no_mangle]
pub static mut field_cache_usage: [u64; 3] = [0; 3];

unsafe fn record(address: usize) -> Option<(*mut Block, usize)> {
    let v = address >> 5;
    let mixed = (v ^ (v >> 17)).wrapping_mul(0x9e3779b97f4a7c15);
    let mut slot = (mixed ^ (mixed >> 32)) & (TABLE - 1);
    for _ in 0..48 {
        let b = addr_of_mut!(field_blocks).cast::<Block>().add(slot);
        if (*b).address == 0 || (*b).address == address {
            return Some((b, slot));
        }
        slot = (slot + 1) & (TABLE - 1);
    }
    None
}
#[no_mangle]
pub unsafe extern "C" fn field_allocate(owner: usize, length: u64, alignment: u32) -> usize {
    let alloc = field_previous_alloc.unwrap_unchecked();
    if length == 0 || length > (BUCKETS as u64 - 1) * 32 || alignment > 32 || field_cache_error != 0
    {
        return alloc(owner, length, alignment);
    }
    let bucket = length.div_ceil(32) as usize;
    let head = addr_of_mut!(HEADS).cast::<u32>().add(bucket);
    if *head != 0 {
        let idx = (*head as usize).wrapping_sub(1);
        if idx < TABLE {
            let b = addr_of_mut!(field_blocks).cast::<Block>().add(idx);
            if (*b).bucket == bucket as u32 && (*b).available != 0 && (*b).address != 0 {
                *head = (*b).next;
                (*b).available = 0;
                (*b).next = 0;
                field_cache_hits += 1;
                return (*b).address;
            }
        }
        field_cache_error = 1;
    }
    let capacity = (bucket * 32) as u64;
    if field_cache_usage[0] >= (TABLE * 3 / 4) as u64
        || field_cache_usage[1] + capacity > 16 * 1024 * 1024
    {
        field_cache_usage[2] += 1;
        return alloc(owner, length, alignment);
    }
    let address = alloc(owner, capacity, 32);
    if address != 0 {
        match record(address) {
            Some((b, _)) if (*b).address == 0 => {
                (*b).address = address;
                (*b).bucket = bucket as u32;
                field_cache_usage[0] += 1;
                field_cache_usage[1] += capacity;
            }
            Some(_) => field_cache_error = 2,
            None => field_cache_usage[2] += 1,
        }
    }
    address
}
#[no_mangle]
pub unsafe extern "C" fn field_deallocate(owner: usize, address: usize) {
    if address == 0 {
        return;
    }
    if let Some((b, slot)) = record(address) {
        if (*b).address != 0 {
            if (*b).available != 0 || (*b).bucket as usize >= BUCKETS {
                field_cache_error = 3;
                return;
            }
            let head = addr_of_mut!(HEADS).cast::<u32>().add((*b).bucket as usize);
            (*b).next = *head;
            (*b).available = 1;
            *head = (slot + 1) as u32;
            return;
        }
    }
    field_previous_free.unwrap_unchecked()(owner, address);
}

#[repr(C)]
#[derive(Clone, Copy, PartialEq)]
pub struct Cars {
    begin: usize,
    end: usize,
    capacity: usize,
}
const EMPTY_CARS: Cars = Cars {
    begin: 0,
    end: 0,
    capacity: 0,
};
#[no_mangle]
pub static mut field_original_controls: Option<Controls> = None;
#[no_mangle]
pub static mut field_engine_cars: *mut Cars = ptr::null_mut();
#[no_mangle]
pub static mut field_owned: Cars = EMPTY_CARS;
#[no_mangle]
pub static mut field_perceived: Cars = EMPTY_CARS;
#[no_mangle]
pub static mut field_perceptions: u64 = 0;
#[no_mangle]
pub static mut field_perception_error: u32 = 0;
#[no_mangle]
pub unsafe extern "C" fn field_acquire_controls(
    driver: usize,
    controls: usize,
    dt: f64,
    request: usize,
) {
    let cars = field_engine_cars;
    let callback = field_original_controls.unwrap_unchecked();
    if cars.is_null() || cars.read() != field_owned {
        field_perception_error = 1;
        callback(driver, controls, dt, request);
        return;
    }
    cars.write(field_perceived);
    callback(driver, controls, dt, request);
    cars.write(field_owned);
    field_perceptions += 1;
}

#[repr(C)]
pub struct Graph {
    clock_return: usize,
    before_solver: usize,
    contact_vtable: usize,
    own_count: u32,
    remote_count: u32,
    own: [usize; 64],
    remote: [usize; 64],
    changes: u64,
    scans: u64,
    invalid: u32,
    counts: [u32; 4096],
}
#[no_mangle]
pub static mut field_contact_graph: Graph = Graph {
    clock_return: 0,
    before_solver: 0,
    contact_vtable: 0,
    own_count: 0,
    remote_count: 0,
    own: [0; 64],
    remote: [0; 64],
    changes: 0,
    scans: 0,
    invalid: 0,
    counts: [0; 4096],
};
#[no_mangle]
pub static mut field_original_counter: Option<Counter> = None;
// Read the unmodified Windows x64 return address before adding a stack frame.
#[unsafe(naked)]
#[no_mangle]
pub unsafe extern "C" fn field_query_counter(_: *mut u64) -> i32 {
    core::arch::naked_asm!("mov rdx, [rsp]", "jmp {}",sym observe_counter);
}
unsafe extern "C" fn observe_counter(value: *mut u64, caller: usize) -> i32 {
    let g = addr_of_mut!(field_contact_graph);
    if (*g).remote_count > 0
        && caller == (*g).clock_return
        && value.sub(1).read() == (*g).before_solver as u64
    {
        (*g).scans += 1;
        if (*g).remote_count > 64 || (*g).own_count > 64 {
            (*g).invalid = 1;
        } else {
            for j in 0..(*g).remote_count as usize {
                let remote = (*g).remote[j] as *const u8;
                let mut node = remote.add(0x30).cast::<*const usize>().read();
                let mut seen = 0;
                while !node.is_null() {
                    seen += 1;
                    if seen > 8192 {
                        (*g).invalid = 1;
                        break;
                    }
                    let joint = node.read() as *const usize;
                    let body = node.add(1).read();
                    if !joint.is_null() && body != 0 && joint.read() == (*g).contact_vtable {
                        for i in 0..(*g).own_count as usize {
                            if (*g).own[i] == body {
                                (*g).counts[i * 64 + j] += 1;
                                (*g).changes += 1;
                                break;
                            }
                        }
                    }
                    node = node.add(2).read() as *const usize;
                }
            }
        }
    }
    field_original_counter.unwrap_unchecked()(value)
}
