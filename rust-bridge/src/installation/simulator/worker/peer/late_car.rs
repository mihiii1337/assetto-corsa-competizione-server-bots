use super::*;

fn car_info(id: u16) -> Vec<u8> {
    // One car with no team name or drivers. Use the server frame length.
    let mut row = vec![0; 4 + 45 + 3 + 13 + 28];
    row[..2].copy_from_slice(&id.to_le_bytes());
    row[12] = 28;
    row[4 + 45 + 3 + 7] = 30;
    let mut frame = ((row.len() + 1) as u16).to_le_bytes().to_vec();
    frame.push(0x23);
    frame.extend(row);
    frame
}

#[test]
fn each_connection_can_report_a_contact_with_a_late_car() -> io::Result<()> {
    let mut buf = [0; 256];
    for primary in [true, false] {
        let (mut peer, server, mut control) = local_pair()?;
        peer.ready = true;
        control.set_read_timeout(Some(Duration::from_secs(2)))?;
        let other = 1024u16;
        let [a, b] = other.to_le_bytes();
        let mut row = [0; 64];
        row[..3].copy_from_slice(&[0x1e, a, b]);
        server.send(&row)?;
        wait_for_packet(&peer.udp)?;
        peer.poll(100, &mut buf, primary, &[1001])?;
        assert!(peer.requested.contains_key(&other));
        let n = server.recv(&mut buf)?;
        assert_eq!(&buf[..n], &[0x22, a, b, 2, 0]);
        peer.contact(other, 101);
        assert!(peer.tx.is_empty());
        assert!(peer.incoming.is_empty());

        peer.rx.extend(car_info(other));
        peer.parse(102)?;
        assert_eq!(peer.models.get(&other), Some(&30));
        assert!(!peer.requested.contains_key(&other));
        server.send(&row)?;
        wait_for_packet(&peer.udp)?;
        peer.poll(103, &mut buf, primary, &[1001])?;
        assert_eq!(peer.incoming.contains_key(&other), primary);
        peer.contact(other, 104);
        peer.flush()?;
        let mut report = [0; 12];
        control.read_exact(&mut report)?;
        let [lo, hi] = peer.car.to_le_bytes();
        assert_eq!(report, [10, 0, 0x19, lo, hi, a, b, 104, 0, 0, 0, 255]);

        peer.rx.extend([3, 0, 0x24, a, b]);
        peer.parse(105)?;
        peer.contact(other, 106);
        assert!(peer.tx.is_empty());
        assert!(peer.incoming.is_empty());
    }
    Ok(())
}

#[test]
fn request_each_unknown_external_car_once_in_a_batch() -> io::Result<()> {
    let (mut peer, server, _control) = local_pair()?;
    peer.ready = true;
    let mut frame = vec![0x39, 4];
    for car in [1001u16, 1002, 1024, 1024] {
        frame.extend(car.to_le_bytes());
        frame.extend([0; 61]);
    }
    server.send(&frame)?;
    peer.udp.set_nonblocking(false)?;
    peer.udp.set_read_timeout(Some(Duration::from_secs(2)))?;
    assert_eq!(peer.udp.peek(&mut [0; 512])?, frame.len());
    peer.udp.set_nonblocking(true)?;
    peer.poll(100, &mut [0; 512], false, &[1001, 1002])?;
    assert_eq!(peer.requested.len(), 1);
    let mut packet = [0; 16];
    let n = server.recv(&mut packet)?;
    assert_eq!(&packet[..n], &[0x22, 0, 4, 2, 0]);
    server.set_nonblocking(true)?;
    assert_eq!(
        server.recv(&mut packet).unwrap_err().kind(),
        ErrorKind::WouldBlock
    );
    assert!(peer.incoming.is_empty());
    Ok(())
}
