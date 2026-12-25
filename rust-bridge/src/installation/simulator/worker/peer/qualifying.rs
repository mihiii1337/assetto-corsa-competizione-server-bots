use super::*;

fn receive(peer: &mut Peer, data: &[u8]) -> io::Result<()> {
    peer.rx.extend((data.len() as u16).to_le_bytes());
    peer.rx.extend(data);
    peer.parse(0)
}

fn clock(peer: &mut Peer, index: u8, kind: u8, markers: u8) -> io::Result<()> {
    let mut data = vec![0x28, index];
    for i in 0..7 {
        if i < markers {
            data.push(1);
            data.extend((i as f32 * 1000.).to_le_bytes());
        } else {
            data.push(0);
        }
    }
    let mut tail = [0; 23];
    tail[18] = kind;
    data.extend(tail);
    receive(peer, &data)
}

#[test]
fn keep_the_connection_but_stop_qualifying_motion_until_placement() -> io::Result<()> {
    let (mut peer, server, _control) = local_pair()?;
    peer.ready = true;
    let packet = [0x1e, 2, 0];
    let mut buf = [0; 64];
    clock(&mut peer, 1, 4, 6)?;
    receive(&mut peer, &[0x3e, 1])?;
    peer.send(&packet)?;
    let n = server.recv(&mut buf)?;
    assert_eq!(&buf[..n], &packet);

    receive(&mut peer, &[0x3e, 2])?;
    clock(&mut peer, 1, 4, 6)?;
    peer.send(&packet)?;
    let [a, b] = peer.car.to_le_bytes();
    receive(&mut peer, &[0x3f, 1, a, b, 9, 11, 12, 13, 14, 1])?;
    clock(&mut peer, 2, 10, 0)?;
    peer.send(&packet)?;
    clock(&mut peer, 2, 10, 2)?;
    peer.send(&packet)?;
    assert_eq!(peer.seq, 1);
    server.send(&[0x14, 1, 2, 3, 4])?;
    wait_for_packet(&peer.udp)?;
    peer.poll(456, &mut buf, false, &[])?;
    let n = server.recv(&mut buf)?;
    assert_eq!(&buf[..n], &[0x16, 2, 0, 1, 2, 3, 4, 200, 1, 0, 0]);

    peer.placed([0.; 3]);
    peer.send(&packet)?;
    assert_eq!(peer.seq, 2);
    let n = server.recv(&mut buf)?;
    assert_eq!(&buf[..n], &packet);
    Ok(())
}

#[test]
fn resume_without_a_grid_after_a_reset_or_another_pit_session() -> io::Result<()> {
    for next in 0..5 {
        let (mut peer, _server, _control) = local_pair()?;
        peer.ready = true;
        clock(&mut peer, 1, 4, 6)?;
        receive(&mut peer, &[0x3e, 2])?;
        assert_eq!(peer.closed_qualifying, Some(1));
        match next {
            0 => clock(&mut peer, 2, 4, 6)?,
            1 => clock(&mut peer, 0, 0, 6)?,
            2 => receive(&mut peer, &[0x3e, 0])?,
            3 => receive(&mut peer, &[0x40])?,
            _ => {
                clock(&mut peer, 1, 4, 0)?;
                clock(&mut peer, 1, 4, 6)?;
            }
        }
        assert_eq!(peer.closed_qualifying, None);
    }
    Ok(())
}

#[test]
fn do_not_stop_motion_for_practice_or_race_results() -> io::Result<()> {
    for kind in [0, 10] {
        let (mut peer, _server, _control) = local_pair()?;
        peer.ready = true;
        clock(&mut peer, 0, kind, 6)?;
        receive(&mut peer, &[0x3e, 1])?;
        assert_eq!(peer.closed_qualifying, None);
    }
    Ok(())
}
