//! Establish one participant's ordinary game TCP and UDP sockets.
use serde::Deserialize;
use std::{
    fmt,
    io::{self, Read, Write},
    net::{Ipv4Addr, SocketAddr, TcpStream, UdpSocket},
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};
#[cfg(feature = "game")]
use std::{
    os::windows::io::{IntoRawSocket, RawSocket},
    slice,
};

fn check_stop(stop: Option<&AtomicBool>) -> io::Result<()> {
    if stop.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
        return Err(io::Error::new(
            io::ErrorKind::Interrupted,
            "Connection stopped.",
        ));
    }
    Ok(())
}

// Keep partial reads across socket timeouts. Read only the current frame.
// The length and payload share one deadline, even if bytes arrive slowly.
fn read_join(
    tcp: &mut TcpStream,
    mut buf: &mut [u8],
    stop: Option<&AtomicBool>,
    deadline: Instant,
) -> io::Result<()> {
    if stop.is_none() {
        return tcp.read_exact(buf);
    }
    while !buf.is_empty() {
        check_stop(stop)?;
        if Instant::now() >= deadline {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "No complete reply from the server.",
            ));
        }
        match tcp.read(buf) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "Incomplete server reply.",
                ))
            }
            Ok(n) => buf = &mut buf[n..],
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::TimedOut
                        | io::ErrorKind::WouldBlock
                        | io::ErrorKind::Interrupted
                ) => {}
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

// ACCD's 0x0c reply carries a one-byte reason followed by three detail fields.
// Store only the code and whether the local input was empty.
#[derive(Debug)]
pub(crate) struct Rejection {
    pub(crate) code: u8,
    empty: bool,
}
#[cfg(any(feature = "game", test))]
impl Rejection {
    pub(crate) fn from_error(error: &io::Error) -> Option<&Self> {
        error.get_ref()?.downcast_ref()
    }
    pub(crate) fn stops_batch(&self) -> bool {
        // Password, protocol, capacity and session lock apply to the whole
        // pending field. Entry restrictions can vary between drivers.
        matches!(self.code, 6..=9 | 12)
    }
}
impl fmt::Display for Rejection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self.code {
            1 => "The server does not accept this car group.",
            4 => "This driver has been kicked from the session.",
            5 => "This driver is banned from the server.",
            6 if self.empty => {
                "This server requires a driver join password. Enter it and start the bots again."
            }
            6 => "The server rejected the join password. Check the driver password and try again.",
            7 | 8 => "The game server requires a different protocol version.",
            9 => "The server has no free driver slots.",
            10 => "This driver does not meet the server's entry requirements.",
            11 => "This car is unavailable or restricted by the entry list.",
            12 => "This session is closed to new drivers.",
            code => return write!(f, "Game server declined the connection (reason {code})."),
        })
    }
}
impl std::error::Error for Rejection {}

fn check_reply(record: &[u8], empty: bool) -> io::Result<()> {
    match record {
        [0x0b, ..] => Ok(()),
        [0x0c, code, ..] => Err(io::Error::new(
            io::ErrorKind::ConnectionRefused,
            Rejection { code: *code, empty },
        )),
        [] | [0x0c] => Err(invalid("Incomplete game server reply.")),
        _ => Err(invalid("Unexpected reply while joining the game server.")),
    }
}
#[derive(Deserialize)]
pub(crate) struct Join {
    pub(crate) host: Ipv4Addr,
    pub(crate) tcp: u16,
    pub(crate) udp: u16,
    pub(crate) password: String,
    pub(crate) identity: String,
    pub(crate) team: String,
    pub(crate) first: String,
    pub(crate) last: String,
    pub(crate) short: String,
    pub(crate) number: u16,
    pub(crate) model: u8,
}
fn wide(out: &mut Vec<u8>, value: &str) -> io::Result<()> {
    let n = u8::try_from(value.chars().count())
        .map_err(|_| invalid("Game text exceeds 255 characters"))?;
    out.push(n);
    for c in value.chars() {
        out.extend_from_slice(&u32::from(c).to_le_bytes());
    }
    Ok(())
}
impl Join {
    fn request(&self) -> io::Result<Vec<u8>> {
        if self.number > 999 || !crate::valid_server_endpoint(self.host, self.tcp, self.udp) {
            return Err(invalid("Invalid game endpoint or race number"));
        }
        let mut out = vec![0, 0, 0x09, 0x00, 0x01];
        for s in [&self.password, &self.first, "", &self.last, "", &self.short] {
            wide(&mut out, s)?;
        }
        let mut driver = [0u8; 41];
        driver[0] = 1;
        for (offset, v) in [
            (4, 0x1f7u32),
            (8, 0x11),
            (12, 0xf3),
            (25, 200),
            (29, 0x1f8),
            (33, 0xf3),
            (37, 0x155),
        ] {
            driver[offset..offset + 4].copy_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&driver);
        wide(&mut out, &self.identity)?;
        out.extend_from_slice(&[0; 8]);
        let mut car = [0u8; 45];
        car[8..12].copy_from_slice(&u32::from(self.number).to_le_bytes());
        out.extend_from_slice(&car);
        out.extend_from_slice(&[0; 2]); // empty skin, banner
        wide(&mut out, &self.team)?;
        out.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0, self.model, 0, 0, 0, 0, 0]);
        let length =
            u16::try_from(out.len() - 2).map_err(|_| invalid("Game handshake exceeds a frame"))?;
        out[..2].copy_from_slice(&length.to_le_bytes());
        Ok(out)
    }
    #[cfg(any(test, feature = "game"))]
    pub(crate) fn connect(&self) -> io::Result<(TcpStream, UdpSocket, Vec<u8>)> {
        self.connect_inner(None)
    }

    pub(crate) fn connect_until_stopped(
        &self,
        stop: &AtomicBool,
    ) -> io::Result<(TcpStream, UdpSocket, Vec<u8>)> {
        self.connect_inner(Some(stop))
    }

    fn connect_inner(
        &self,
        stop: Option<&AtomicBool>,
    ) -> io::Result<(TcpStream, UdpSocket, Vec<u8>)> {
        check_stop(stop)?;
        let packet = self.request()?;
        let timeout = Duration::from_secs(5);
        let mut tcp =
            TcpStream::connect_timeout(&SocketAddr::from((self.host, self.tcp)), timeout)?;
        check_stop(stop)?;
        tcp.set_read_timeout(Some(if stop.is_some() {
            Duration::from_millis(100)
        } else {
            timeout
        }))?;
        tcp.set_write_timeout(Some(timeout))?;
        let udp = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
        udp.connect((self.host, self.udp))?;
        tcp.write_all(&packet)?;
        let mut length = [0; 2];
        let deadline = Instant::now() + timeout;
        read_join(&mut tcp, &mut length, stop, deadline)?;
        let mut record = vec![0; usize::from(u16::from_le_bytes(length))];
        read_join(&mut tcp, &mut record, stop, deadline)?;
        check_stop(stop)?;
        check_reply(&record, self.password.is_empty())?;
        // The new owner manages read timeouts with its own socket interface.
        tcp.set_read_timeout(None)?;
        tcp.set_write_timeout(None)?;
        Ok((tcp, udp, record))
    }
}
#[cfg(feature = "game")]
#[repr(C)]
pub struct Connected {
    tcp: RawSocket,
    udp: RawSocket,
    length: usize,
}

/// # Safety
/// Input is a valid UTF-8 JSON buffer of `size` bytes. `welcome` and `error`
/// are writable arrays of 65535 and 256 bytes respectively. On success the caller
/// takes ownership of both Windows sockets. No ownership transfers on error.
#[cfg(feature = "game")]
#[no_mangle]
pub unsafe extern "C" fn bridge_join(
    request: *const u8,
    size: usize,
    out: &mut Connected,
    welcome: &mut [u8; 65535],
    error: &mut [u8; 256],
) -> i32 {
    if request.is_null() || size > 131072 {
        return -1;
    }
    let result = (|| -> io::Result<()> {
        let spec: Join = serde_json::from_slice(slice::from_raw_parts(request, size))
            .map_err(|_| invalid("Invalid participant settings"))?;
        let (tcp, udp, frame) = spec.connect()?;
        welcome[..frame.len()].copy_from_slice(&frame);
        *out = Connected {
            tcp: tcp.into_raw_socket(),
            udp: udp.into_raw_socket(),
            length: frame.len(),
        };
        Ok(())
    })();
    if let Err(e) = result {
        let text = e.to_string();
        let end = text.len().min(error.len() - 1);
        error[..end].copy_from_slice(&text.as_bytes()[..end]);
        error[end] = 0;
        return -1;
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{net::TcpListener, thread};
    #[test]
    fn server_declines_are_scoped_and_never_include_password_text() {
        for (code, shared) in [
            (1, false),
            (4, false),
            (5, false),
            (6, true),
            (7, true),
            (8, true),
            (9, true),
            (10, false),
            (11, false),
            (12, true),
            (255, false),
        ] {
            let mut reply = [0; 14];
            reply[..2].copy_from_slice(&[0x0c, code]);
            let error = check_reply(&reply, false).unwrap_err();
            let rejection = Rejection::from_error(&error).unwrap();
            assert_eq!(rejection.code, code);
            assert_eq!(rejection.stops_batch(), shared);
            assert_eq!(error.to_string().contains("password"), code == 6);
        }
        assert!(check_reply(&[12, 6], true)
            .unwrap_err()
            .to_string()
            .contains("requires"));
        assert!(check_reply(&[12, 6], false)
            .unwrap_err()
            .to_string()
            .contains("rejected"));
        for record in [&[][..], &[12], &[3, 6]] {
            assert!(Rejection::from_error(&check_reply(record, true).unwrap_err()).is_none());
        }
    }
    fn local_join() -> (TcpListener, UdpSocket, Join) {
        let l = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let u = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let j = Join {
            host: Ipv4Addr::LOCALHOST,
            tcp: l.local_addr().unwrap().port(),
            udp: u.local_addr().unwrap().port(),
            password: String::new(),
            identity: "DRIVER".into(),
            team: "Mïsano".into(),
            first: "É".into(),
            last: "R".into(),
            short: "R".into(),
            number: 109,
            model: 35,
        };
        (l, u, j)
    }

    #[test]
    fn validate_the_destination_without_sending_a_join_request() {
        let (_listener, _udp, mut join) = local_join();
        let request = join.request().unwrap();
        for host in ["10.2.3.4", "192.0.2.5", "203.0.113.17", "223.1.2.3"] {
            join.host = host.parse().unwrap();
            assert_eq!(join.request().unwrap(), request);
        }
        for host in [
            "0.0.0.0",
            "0.1.2.3",
            "224.0.0.1",
            "239.1.2.3",
            "240.1.2.3",
            "255.255.255.255",
        ] {
            join.host = host.parse().unwrap();
            assert!(join.request().is_err());
        }
        join.host = Ipv4Addr::LOCALHOST;
        for (tcp, udp, number) in [(0, 1, 999), (1, 0, 999), (1, 1, 1000)] {
            join.tcp = tcp;
            join.udp = udp;
            join.number = number;
            assert!(join.request().is_err());
        }
    }

    #[test]
    fn stop_before_connect_or_with_an_incomplete_welcome() {
        let (listener, _udp, join) = local_join();
        let stop = AtomicBool::new(true);
        assert_eq!(
            join.connect_until_stopped(&stop).unwrap_err().kind(),
            io::ErrorKind::Interrupted
        );
        listener.set_nonblocking(true).unwrap();
        assert_eq!(
            listener.accept().unwrap_err().kind(),
            io::ErrorKind::WouldBlock
        );

        for partial in [&[][..], &[3], &[3, 0, 0x0b]] {
            let (listener, _udp, join) = local_join();
            let stop = AtomicBool::new(false);
            thread::scope(|scope| {
                let client = scope.spawn(|| join.connect_until_stopped(&stop));
                let (mut server, _) = listener.accept().unwrap();
                let mut buf = join.request().unwrap();
                server.read_exact(&mut buf).unwrap();
                server.write_all(partial).unwrap();
                thread::sleep(Duration::from_millis(40));
                let start = Instant::now();
                stop.store(true, Ordering::Relaxed);
                assert_eq!(
                    client.join().unwrap().unwrap_err().kind(),
                    io::ErrorKind::Interrupted
                );
                assert!(start.elapsed() < Duration::from_secs(2));
            });
        }
    }

    #[test]
    fn delayed_welcome_keeps_the_partial_prefix_and_payload() {
        let (listener, _udp, join) = local_join();
        let mut request = join.request().unwrap();
        let server = thread::spawn(move || {
            let (mut tcp, _) = listener.accept().unwrap();
            tcp.read_exact(&mut request).unwrap();
            tcp.write_all(&[2]).unwrap();
            thread::sleep(Duration::from_millis(210));
            tcp.write_all(&[0, 0x0b]).unwrap();
            thread::sleep(Duration::from_millis(210));
            tcp.write_all(&[4, 1, 0, 0x28]).unwrap();
        });
        let (mut stream, _, frame) = join.connect_until_stopped(&AtomicBool::new(false)).unwrap();
        assert_eq!(frame, [0x0b, 4]);
        assert!(stream.read_timeout().unwrap().is_none());
        let mut next = [0; 3];
        stream.read_exact(&mut next).unwrap();
        assert_eq!(next, [1, 0, 0x28]);
        server.join().unwrap();
    }

    #[test]
    fn fragmented_reply_leaves_the_next_frame_on_the_same_socket() {
        let (l, _u, j) = local_join();
        let expected = j.request().unwrap();
        let server = thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            let mut bytes = vec![0; expected.len()];
            s.read_exact(&mut bytes).unwrap();
            assert_eq!(bytes, expected);
            assert_eq!(
                usize::from(u16::from_le_bytes([bytes[0], bytes[1]])),
                bytes.len() - 2
            );
            assert_eq!(&bytes[2..11], &[9, 0, 1, 0, 1, 0xc9, 0, 0, 0]);
            s.write_all(&[2]).unwrap();
            s.write_all(&[0, 0x0b, 5, 1, 0, 0x28]).unwrap();
        });
        let (mut tcp, _, welcome) = j.connect().unwrap();
        assert_eq!(welcome, [0x0b, 5]);
        let mut next = [0; 3];
        tcp.read_exact(&mut next).unwrap();
        assert_eq!(next, [1, 0, 0x28]);
        server.join().unwrap();
        assert!(wide(&mut Vec::new(), &"a".repeat(256)).is_err());
    }
}
