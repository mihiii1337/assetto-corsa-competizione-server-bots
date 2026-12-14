//! Poll the whole field in one nonblocking Winsock call. The caller retains socket ownership.
use std::slice;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PollFd {
    socket: usize,
    events: i16,
    returned: i16,
}

#[link(name = "ws2_32")]
extern "system" {
    fn WSAPoll(fds: *mut PollFd, count: u32, timeout: i32) -> i32;
    fn WSAGetLastError() -> i32;
}

/// # Safety
/// `fds` must point to a writable array of `count` poll descriptors, each with a live
/// connected socket owned by this thread. Winsock must already be initialized.
#[no_mangle]
pub unsafe extern "C" fn bridge_poll(fds: *mut PollFd, count: usize) -> i32 {
    if count == 0 {
        return 0;
    }
    if fds.is_null() || count > 128 {
        return -1;
    }
    for fd in slice::from_raw_parts_mut(fds, count) {
        fd.events = 0x0100; // POLLRDNORM
        fd.returned = 0;
    }
    let n = WSAPoll(fds, count as u32, 0);
    if n < 0 {
        -WSAGetLastError()
    } else {
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::Write,
        net::{TcpListener, TcpStream, UdpSocket},
        os::windows::io::AsRawSocket,
        time::{Duration, Instant},
    };

    #[test]
    fn independent_tcp_and_udp_sockets_share_one_poll() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let mut tx = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let (rx, _) = listener.accept().unwrap();
        let dg = UdpSocket::bind("127.0.0.1:0").unwrap();
        let mut fds = [
            PollFd {
                socket: rx.as_raw_socket() as usize,
                ..Default::default()
            },
            PollFd {
                socket: dg.as_raw_socket() as usize,
                ..Default::default()
            },
        ];
        assert_eq!(unsafe { bridge_poll(fds.as_mut_ptr(), 2) }, 0);
        tx.write_all(b"session").unwrap();
        dg.send_to(b"motion", dg.local_addr().unwrap()).unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        while unsafe { bridge_poll(fds.as_mut_ptr(), 2) } != 2 {
            assert!(Instant::now() < deadline);
            std::thread::yield_now();
        }
        assert!(fds.iter().all(|x| x.returned != 0));
    }
}
