//! Publish a complete field over its existing, connected Windows game sockets.
//! One simulation thread owns the guest and all sockets during this call.
use super::{bridge_motion, Writer, INVALID};
use std::ffi::c_void;

#[link(name = "ws2_32")]
extern "system" {
    fn send(s: usize, buf: *const u8, len: i32, flags: i32) -> i32;
    fn WSAGetLastError() -> i32;
}

#[repr(C)]
pub struct Publisher {
    car: u64,
    socket: usize,
    connection: u32,
    slot: u32,
}

/// `peers` contains count live socket handles in registration order.
/// `completed` records exactly the successful prefix, including on an error.
#[no_mangle]
pub unsafe extern "C" fn bridge_publish(
    vm: *mut c_void,
    base: u64,
    buffer: u64,
    payload: u64,
    peers: *const Publisher,
    count: usize,
    sequence: u32,
    stamp: u32,
    completed: *mut usize,
) -> i32 {
    let Some(done) = completed.as_mut() else {
        return INVALID;
    };
    *done = 0;
    if count > 64 || (count != 0 && peers.is_null()) {
        return INVALID;
    }
    if count == 0 {
        return 0;
    }
    for peer in std::slice::from_raw_parts(peers, count) {
        let w = Writer {
            buffer,
            payload,
            car: peer.car,
            connection: peer.connection,
            slot: peer.slot,
            sequence,
            stamp,
            ping: 0,
        };
        let mut packet = [0u8; 68];
        let err = bridge_motion(vm, base, &w, &mut packet);
        if err != 0 {
            return err;
        }
        if packet[0] != 0x1e
            || u32::from(u16::from_le_bytes([packet[1], packet[2]])) != peer.connection
            || u32::from(u16::from_le_bytes([packet[3], packet[4]])) != peer.slot
        {
            return INVALID;
        }
        let sent = send(peer.socket, packet.as_ptr(), packet.len() as i32, 0);
        if sent < 0 {
            return -WSAGetLastError();
        }
        if sent != packet.len() as i32 {
            return -4;
        }
        *done += 1;
    }
    0
}
