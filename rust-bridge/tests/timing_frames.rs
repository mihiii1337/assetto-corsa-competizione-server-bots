//! Compare accepted records with the original local field across a clock wrap.
use misano_bridge::independent::{Entry, Worker};
use server_bots_sim::{dynamics::HZ, race::ClosedCourse};

#[test]
fn separate_occupants_share_the_clock_and_keep_every_sector() {
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_timing([140., 141., 142.])
        .unwrap();
    let a = Entry {
        number: 720,
        slot: 24,
    };
    let b = Entry { number: 6, slot: 3 };
    let former = Entry {
        number: b.number,
        slot: 1,
    };
    let start = u32::MAX - 4_999;
    let mut field = Worker::new(&course, vec![former], 9, start, 3_000, 7_000).unwrap();
    assert!(field.timing().is_none());
    field.collect_timing(140_000, 150_000).unwrap();
    for (flag, end) in [(7_000, 8_000), (8_000, 8_000), (10_000, u32::MAX)] {
        assert!(field.collect_timing(flag, end).is_err());
    }
    field.advance(9, 12).unwrap();
    assert!(field.collect_timing(8_000, 10_000).is_err());
    field.assign(9, vec![a, b]).unwrap();
    let timing = field.timing().unwrap();
    assert!(timing.stats(former).is_none());
    assert!(timing
        .stats(Entry {
            number: a.number,
            slot: b.slot
        })
        .is_none());
    let mut simultaneous = false;
    let mut laps = [0; 2];
    for _ in 0..135 {
        field.advance(9, HZ).unwrap();
        let timing = field.timing().unwrap();
        let mut frames = timing.frames().iter();
        for report in field.crossings().iter().filter(|r| r.sector != 0) {
            let record = frames.next().unwrap();
            assert_eq!(
                (record.entry.number, record.entry.slot),
                (report.number, report.slot)
            );
            assert_eq!(record.sector, report.sector);
            let data = record.bytes();
            let index = usize::from(report.sector - 1);
            assert_eq!(data.len(), if index == 2 { 29 } else { 14 });
            assert_eq!(&data[..3], &[12, 0, 0x20]);
            assert_eq!(&data[3..7], &(report.splits_ms[index] as u32).to_le_bytes());
            assert_eq!(data[7], report.sector - 1);
            assert_eq!(&data[8..12], &report.stamp_ms.to_le_bytes());
            assert_eq!(&data[12..14], &[0, 0]);
            assert!(report.stamp_ms < 150_000);
            if index == 2 {
                assert_eq!(&data[14..17], &[13, 0, 0x21]);
                let elapsed = (report.time_ms - report.start_ms) as i32;
                assert_eq!(&data[17..21], &elapsed.to_le_bytes());
                assert_eq!(&data[21..25], &report.stamp_ms.to_le_bytes());
                assert_eq!(&data[25..], &[0; 4]);
                let stats = timing.stats(record.entry).unwrap();
                laps[usize::from(record.entry == b)] += 1;
                assert_eq!(
                    (stats.last, stats.verdict),
                    (Some(elapsed), Some("Eligible"))
                );
            }
        }
        assert!(frames.next().is_none());
        if timing.frames().len() > 1 {
            simultaneous = true;
            let before = timing.frames().to_vec();
            assert!(field.advance(10, HZ).is_err());
            assert_eq!(field.timing().unwrap().frames(), before);
        }
    }
    assert!(simultaneous);
    for (entry, count) in [(a, laps[0]), (b, laps[1])] {
        assert!(count >= 2);
        let stats = field.timing().unwrap().stats(entry).unwrap();
        assert_eq!(
            (stats.laps, stats.measured, stats.eligible),
            (count, count, count)
        );
        assert!(stats.sectors >= 3 * count);
    }
}
