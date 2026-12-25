//! Ordinary server welcome, spawn and result records. Only display and assignment
//! fields are retained. All other sections are consumed within the input frame.
#[cfg(any(feature = "game", test))]
pub(crate) use crate::grid::grid;
use crate::INVALID;
use serde::Serialize;
use std::collections::BTreeMap;
#[cfg(feature = "game")]
use std::slice;

type Result<T> = std::result::Result<T, i32>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RaceRow {
    pub id: u16,
    pub number: u16,
    pub position: u16,
    pub laps: u16,
    pub best_ms: Option<u32>,
}

/// Read a live race table. Keep only the local car and the lap count in row one.
pub(crate) fn race_standing(frame: &[u8], car: u16) -> Option<(RaceRow, u16)> {
    let mut r = Reader(frame.strip_prefix(&[0x36])?);
    let mut own = None;
    let mut leader = None;
    let mut ids = std::collections::BTreeSet::new();
    let mut duplicate = false;
    let race = r
        .leaderboard(|row| {
            duplicate |= !ids.insert(row.id);
            if row.position == 1 {
                leader = Some(row.laps);
            }
            if row.id == car {
                own = Some(row);
            }
        })
        .ok()?;
    if !race || duplicate || !r.0.is_empty() {
        return None;
    }
    Some((own?, leader?))
}

/// A results message contains the previous sessions and then the current
/// session. Keep only the last leaderboard. Ignore reset messages.
pub(crate) fn race_results(frame: &[u8], index: u8) -> Result<Vec<RaceRow>> {
    let mut r = Reader(frame);
    if r.u8()? != 0x3e || r.u8()? != index.checked_add(1).ok_or(INVALID)? {
        return Err(INVALID);
    }
    for _ in 0..index {
        r.bytes(23)?;
        r.leaderboard(|_| {})?;
    }
    if r.bytes(23)?[18] != 10 {
        return Err(INVALID);
    }
    let mut rows = Vec::new();
    if !r.leaderboard(|row| rows.push(row))? || rows.is_empty() || !r.0.is_empty() {
        return Err(INVALID);
    }
    let mut ids = std::collections::BTreeSet::new();
    if rows.iter().any(|r| !ids.insert(r.id)) {
        return Err(INVALID);
    }
    Ok(rows)
}

pub(crate) struct Reader<'a>(pub(crate) &'a [u8]);
impl<'a> Reader<'a> {
    fn bytes(&mut self, n: usize) -> Result<&'a [u8]> {
        let (prefix, tail) = self.0.split_at_checked(n).ok_or(INVALID)?;
        self.0 = tail;
        Ok(prefix)
    }
    fn u8(&mut self) -> Result<u8> {
        Ok(self.bytes(1)?[0])
    }
    fn u16(&mut self) -> Result<u16> {
        Ok(u16::from_le_bytes(self.bytes(2)?.try_into().unwrap()))
    }
    fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.bytes(4)?.try_into().unwrap()))
    }
    fn counted(&mut self, size: usize) -> Result<()> {
        let n = usize::from(self.u8()?);
        self.bytes(n * size)?;
        Ok(())
    }
    fn ks(&mut self) -> Result<&'a [u8]> {
        let n = usize::from(self.u16()?);
        self.bytes(n)
    }
    fn wide(&mut self) -> Result<String> {
        let n = usize::from(self.u8()?);
        let raw = self.bytes(n * 4)?;
        Ok(raw
            .as_chunks::<4>()
            .0
            .iter()
            .map(|w| char::from_u32(u32::from_le_bytes(*w)))
            .collect::<Option<String>>()
            .unwrap_or_else(|| "<non-unicode>".into()))
    }
    pub(crate) fn spawn(&mut self) -> Result<Spawn> {
        let car = self.u16()?;
        let slots = [self.u8()?, self.u8()?];
        let info = self.bytes(45)?;
        let number = i32::from_le_bytes(info[8..12].try_into().unwrap());
        self.counted(4)?;
        self.bytes(1)?;
        let team = self.wide()?;
        self.bytes(2)?;
        self.counted(4)?;
        self.counted(4)?;
        self.bytes(2)?;
        let model = self.bytes(7)?[1];
        let mut profile = None;
        for i in 0..self.u8()? {
            let first = self.wide()?;
            self.counted(4)?;
            let last = self.wide()?;
            self.counted(4)?;
            self.counted(4)?;
            self.bytes(41)?;
            self.counted(4)?;
            if i == 0 {
                profile = Some(Profile {
                    team: team.clone(),
                    first,
                    last,
                });
            }
        }
        self.bytes(27)?;
        Ok(Spawn {
            car,
            number,
            model,
            slots,
            profile,
        })
    }
    fn leaderboard(&mut self, mut visit: impl FnMut(RaceRow)) -> Result<bool> {
        self.bytes(4)?;
        self.counted(4)?;
        let formation = self.u8()? != 0;
        for i in 0..self.u16()? {
            let id = self.u16()?;
            let number = self.u16()?;
            self.bytes(4)?;
            if self.u8()? != 0 {
                self.bytes(6)?;
            }
            if formation {
                self.bytes(1)?;
            }
            self.counted(4)?;
            for _ in 0..self.u8()? {
                for _ in 0..4 {
                    self.counted(4)?;
                }
                self.bytes(3)?;
            }
            self.bytes(2)?;
            let best = self.u32()?;
            self.bytes(4)?;
            let laps = self.u16()?;
            self.bytes(5)?;
            visit(RaceRow {
                id,
                number,
                position: i + 1,
                laps,
                best_ms: (best > 0 && best < i32::MAX as u32).then_some(best),
            });
            let width = if self.u8()? != 0 { 4 } else { 2 };
            self.counted(width)?;
            self.counted(width)?;
            self.bytes(2)?;
        }
        self.bytes(2)?;
        Ok(formation)
    }
    fn welcome_tail(&mut self, track: &str) -> Result<Option<[f32; 3]>> {
        let count = self.u16()?;
        let mut zones = None;
        for _ in 0..count {
            let n = usize::from(self.u8()?);
            let name = self.bytes(n * 4)?;
            let event = self.bytes(136)?;
            // A single event identifies the current circuit. Ignore other
            // formats for the ordinary pit assignment.
            if count == 1
                && event[..3] == [1, 32, 3]
                && name
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|v| u32::from_le_bytes(*v))
                    .eq(track.chars().map(u32::from))
            {
                zones = Some(std::array::from_fn(|i| {
                    let at = 3 + 4 * i;
                    f32::from_le_bytes(event[at..at + 4].try_into().unwrap())
                }));
            }
        }
        self.bytes(1)?;
        for _ in 0..7 {
            if self.u8()? != 0 {
                self.bytes(4)?;
            }
        }
        self.bytes(23)?;
        self.leaderboard(|_| {})?;
        self.bytes(48)?;
        for _ in 0..2 {
            let n = self.u16()? as i16;
            self.bytes((n.max(0) as usize) * 4)?;
        }
        self.bytes(68)?;
        self.counted(23)?;
        self.bytes(2)?;
        for _ in 0..3 {
            self.ks()?;
        }
        self.bytes(6)?;
        self.counted(4)?;
        self.bytes(6)?;
        self.ks()?;
        self.ks()?;
        for _ in 0..self.u32()? {
            for _ in 0..3 {
                self.ks()?;
            }
            self.bytes(15)?;
        }
        Ok(zones)
    }
}
#[derive(Serialize)]
struct Profile {
    first: String,
    last: String,
    team: String,
}
#[derive(Serialize)]
pub(crate) struct Spawn {
    pub(crate) car: u16,
    pub(crate) number: i32,
    pub(crate) model: u8,
    pub(crate) slots: [u8; 2],
    profile: Option<Profile>,
}
#[derive(Serialize)]
pub(crate) struct Welcome {
    pub(crate) udp_port: u16,
    pub(crate) conn_id: u16,
    pub(crate) car_index: u32,
    pub(crate) server_name: String,
    pub(crate) track: String,
    pub(crate) spawns: BTreeMap<u16, Spawn>,
    #[serde(skip)]
    pub(crate) zones: Option<[f32; 3]>,
    #[serde(skip)]
    pub(crate) formation_type: u8,
    #[serde(skip)]
    pub(crate) fast_rolling_start: u8,
    pub(crate) consumed: usize,
}
impl Welcome {
    pub(crate) fn read(packet: &[u8]) -> Result<Self> {
        let mut r = Reader(packet);
        if r.u8()? != 0x0b {
            return Err(INVALID);
        }
        let udp_port = r.u16()?;
        if r.u8()? != 0x12 {
            return Err(INVALID);
        }
        let conn_id = r.u16()?;
        if conn_id == u16::MAX {
            return Err(INVALID);
        }
        let car_index = r.u32()?;
        let server_name = String::from_utf8_lossy(r.ks()?).into_owned();
        let track = String::from_utf8_lossy(r.ks()?).into_owned();
        let mut spawns = BTreeMap::new();
        for _ in 0..r.u8()? {
            let entry = r.spawn()?;
            if spawns.insert(entry.car, entry).is_some() {
                return Err(INVALID);
            }
        }
        // The last two realism settings are fastRollingStart and a spare
        // byte. The procedure at the end of the welcome is independent.
        let rules = r.bytes(102)?;
        let fast_rolling_start = rules[7 + 16 + 6 + 22];
        let zones = r.welcome_tail(&track)?;
        // The last three bytes contain the active procedure and two
        // reserved bytes. The earlier rules can contain a default value.
        let formation_type = r.u8()?;
        r.bytes(2)?;
        Ok(Self {
            udp_port,
            conn_id,
            car_index,
            server_name,
            track,
            spawns,
            zones,
            formation_type,
            fast_rolling_start,
            consumed: packet.len() - r.0.len(),
        })
    }
}
/// # Safety
/// Supply one complete server welcome, spawn, or race grid frame. A null output returns
/// the required JSON length. Callers retain ownership of both buffers.
#[cfg(feature = "game")]
#[no_mangle]
pub unsafe extern "C" fn bridge_roster_packet(
    buf: *const u8,
    len: usize,
    out: *mut u8,
    cap: usize,
    n: &mut usize,
) -> i32 {
    crate::status((|| {
        if buf.is_null() || !(1..=65535).contains(&len) {
            return Err(INVALID);
        }
        let data = slice::from_raw_parts(buf, len);
        let json = match data[0] {
            0x0b => serde_json::to_vec(&Welcome::read(data)?),
            0x23 => serde_json::to_vec(&Reader(&data[1..]).spawn()?),
            0x3f => serde_json::to_vec(&grid(&data[1..])?),
            _ => return Err(INVALID),
        }
        .map_err(|_| INVALID)?;
        *n = json.len();
        if !out.is_null() {
            if cap < *n {
                return Err(INVALID);
            }
            std::ptr::copy_nonoverlapping(json.as_ptr(), out, *n);
        }
        Ok(())
    })())
}
#[cfg(test)]
mod tests {
    use super::*;
    fn append_table(out: &mut Vec<u8>, kind: u8, ids: &[u16]) {
        let mut header = [0; 23];
        header[18] = kind;
        out.extend(header);
        out.extend([0; 4]);
        out.push(3);
        out.extend([0; 12]);
        out.push(u8::from(kind == 10));
        out.extend((ids.len() as u16).to_le_bytes());
        for (i, id) in ids.iter().enumerate() {
            out.extend(id.to_le_bytes());
            out.extend((42 + i as u16).to_le_bytes());
            out.extend([0; 4]);
            out.push(1);
            out.extend([0; 6]);
            if kind == 10 {
                out.push(0);
            }
            out.extend([0, 1]);
            for _ in 0..4 {
                out.extend([1, 90, 0, 0, 0]);
            }
            out.extend([0; 3 + 2]);
            out.extend(if i == 0 { 84_325u32 } else { i32::MAX as u32 }.to_le_bytes());
            out.extend([0; 4]);
            out.extend((10 - i as u16).to_le_bytes());
            out.extend([0; 5]);
            out.push(i as u8);
            for _ in 0..2 {
                out.push(1);
                out.extend(vec![0; if i == 0 { 2 } else { 4 }]);
            }
            out.extend([0; 2]);
        }
        out.extend([u8::from(kind == 10), 0]);
    }

    #[test]
    fn read_only_the_last_race_in_server_order() {
        let mut frame = vec![0x3e, 3];
        append_table(&mut frame, 0, &[13]);
        append_table(&mut frame, 4, &[5, 13]);
        append_table(&mut frame, 10, &[13, 5]);
        assert_eq!(
            race_results(&frame, 2).unwrap(),
            [
                RaceRow {
                    id: 13,
                    number: 42,
                    position: 1,
                    laps: 10,
                    best_ms: Some(84_325)
                },
                RaceRow {
                    id: 5,
                    number: 43,
                    position: 2,
                    laps: 9,
                    best_ms: None
                },
            ]
        );
        for n in 0..frame.len() {
            assert!(race_results(&frame[..n], 2).is_err());
        }
        assert!(race_results(&frame, 1).is_err());
        frame.push(0);
        assert!(race_results(&frame, 2).is_err());
    }

    #[test]
    fn reject_reset_wrong_session_and_duplicate_cars_in_race_results() {
        assert!(race_results(&[0x3e, 0], u8::MAX).is_err());
        for (kind, ids) in [(4, vec![3]), (10, vec![]), (10, vec![2, 2])] {
            let mut frame = vec![0x3e, 1];
            append_table(&mut frame, kind, &ids);
            assert!(race_results(&frame, 0).is_err());
        }
    }

    #[test]
    fn grid_preserves_wire_order_and_rejects_duplicate_cars() {
        let mut payload = vec![2, 41, 0, 3, 1, 2, 3, 4, 5, 4, 0, 9, 11, 12, 13, 14, 2];
        let rows = grid(&payload).unwrap();
        assert_eq!(
            (rows[0].slot, rows[0].car_id, rows[0].qualifying_ms),
            (1, 41, 0x04030201)
        );
        assert_eq!(
            (rows[1].slot, rows[1].car_id, rows[1].driver, rows[1].status),
            (2, 4, 9, 2)
        );
        assert!(grid(&payload[..16]).is_err());
        payload[9] = 41;
        assert!(grid(&payload).is_err());
        assert!(grid(&[0]).unwrap().is_empty());
    }
    #[test]
    fn server_assignment_survives_reader_and_truncated_frames_fail() {
        let mut packet = vec![0; 4 + 45];
        packet[..4].copy_from_slice(&[7, 0, 24, 11]);
        packet[12] = 28;
        packet.extend([0; 3]);
        packet.extend([0; 2 + 1 + 1 + 2 + 7]);
        *packet.iter_mut().rev().nth(5).unwrap() = 30;
        packet.extend([0; 1 + 27]);
        let mut reader = Reader(&packet);
        let row = reader.spawn().unwrap();
        assert!(reader.0.is_empty());
        assert_eq!(
            (row.car, row.number, row.model, row.slots),
            (7, 28, 30, [24, 11])
        );
        for end in 0..packet.len() {
            assert!(Reader(&packet[..end]).spawn().is_err());
        }
    }
}
