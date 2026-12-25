//! Mirror other LAN entrants into the shared simulator. No second driver is created.
use super::*;
use crate::{world::WorldBuilder, Opponent};
use serde_json::Value;
use std::io::Read;

// The provider converts this setting to a time offset. It is not a delay in ms.
// At 40 m/s with reports every 30 ms, 100 put the body over 5 m behind.
// Zero put it ahead. Keep a small margin for variations in the report clock.
const REMOTE_MOTION_SETTING: f64 = 45.;

struct Shape {
    params: u64,
    mesh: [u64; 3],
    radius: f32,
}
struct Remote {
    provider: u64,
    view: Opponent,
    model: u8,
    last: u64,
    stamp: u32,
    seq: u8,
}
#[derive(Default)]
pub(super) struct Traffic {
    model_dir: PathBuf,
    shapes: BTreeMap<u8, Shape>,
    live: BTreeMap<u16, Remote>,
    contact_epoch: u64,
    scratch: u64,
    pub received: u64,
    pub unknown: u64,
    changes: u64,
    counts: BTreeMap<(i32, u16), (u32, u64)>,
    pub reported: u64,
}
fn field(v: &Value) -> Result<f32> {
    v.as_f64()
        .map(|f| f as f32)
        .filter(|f| f.is_finite())
        .ok_or(INVALID)
}
impl Shape {
    fn load(
        b: &mut WorldBuilder,
        w: &Simulator,
        model: u8,
        model_dir: &Path,
    ) -> Result<Option<Self>> {
        let g = &w.g;
        let (params, radius, geometry) = if let Some((&id, m)) = w
            .models
            .iter()
            .find(|(id, m)| w.parameters.contains_key(id) && m["carModel"] == model)
        {
            (
                w.parameters[&id],
                field(&m["compoundAero"]["tyres"][0]["fields"]["0x14"])?,
                m["geometry"].clone(),
            )
        } else {
            let path = model_dir.join(format!("{model}.json.gz"));
            let Ok(f) = fs::File::open(path) else {
                return Ok(None);
            };
            let Ok(m) = serde_json::from_reader::<_, Value>(
                flate2::read::GzDecoder::new(f).take(8 * 1024 * 1024),
            ) else {
                return Ok(None);
            };
            if m["version"] != 1 || m["build"] != GAME_HASH || m["model"] != model {
                return Ok(None);
            }
            let params = b.allocate(0xe88)?;
            g.call(0xe6f0a0, &[params], &[], &[])?;
            if g.reg_bits(35)? != params {
                return Err(INVALID);
            }
            for offset in [0x8b0, 0x8b8, 0x8bc, 0x8c0, 0x8c4, 0x8c8] {
                g.write(
                    params + offset,
                    field(&m["carDataFloats"][format!("0x{offset:x}")])?,
                )?;
            }
            let mass = field(&m["mass"])?;
            let inertia: [f64; 3] =
                serde_json::from_value(m["inertiaBox"].clone()).map_err(|_| INVALID)?;
            if !(500.0..2500.).contains(&mass) || inertia.iter().any(|n| !n.is_finite() || *n <= 0.)
            {
                return Err(INVALID);
            }
            g.write(
                params + 0x54c,
                serde_json::from_value::<u32>(m["modelValue"].clone()).map_err(|_| INVALID)?,
            )?;
            g.write(params + 0x20, mass)?;
            g.write(params + 0x30, inertia)?;
            (params, field(&m["frontRadius"])?, m["geometry"].clone())
        };
        if !(0.15..0.6).contains(&radius) {
            return Err(INVALID);
        }
        Ok(Some(Self {
            params,
            radius,
            mesh: b.remote_buffers(geometry)?,
        }))
    }
}
fn create(
    w: &Simulator,
    b: &mut WorldBuilder,
    shape: &Shape,
    raw: &[u8; 63],
    slot: u16,
    model: u8,
) -> Result<Remote> {
    let g = &w.g;
    let args = b.allocate(0x1000)?;
    let input = b.allocate(24)?;
    g.write(input, <[u8; 12]>::try_from(&raw[21..33]).unwrap())?;
    g.write(input + 12, <[u8; 12]>::try_from(&raw[9..21]).unwrap())?;
    g.call(0x10b9e50, &[args], &[], &[])?;
    g.write(args, w.engine)?;
    g.write(args + 0x88, w.track)?;
    g.call(0x34554e0, &[args + 0x90, input, input + 12], &[], &[])?;
    g.call(0x10b84a0, &[args + 0xd0, shape.params], &[], &[])?;
    if g.read::<u64>(args + 0xd0 + 0x868)? == 0 {
        let e = b.allocate(0x6e0)?;
        g.write(e + 0x238, shape.radius)?;
        g.write(args + 0xd0 + 0x868, [e, e + 0x6e0, e + 0x6e0])?;
    }
    g.write(args + 0xf58, slot)?;
    g.write(args + 0xf60, REMOTE_MOTION_SETTING)?;
    let provider = b.allocate(0x28a0)?;
    g.call(0x34a29c0, &[provider, args], &[], &[])?;
    if g.reg_bits(35)? != provider || g.read::<u64>(provider)? != GAME + 0x45c91f0 {
        return Err(INVALID);
    }
    let wrapper = g.read::<u64>(provider + 0x2018)?;
    let body = g.read::<u64>(wrapper + 8)?;
    let [v, i, m] = shape.mesh;
    g.call(0x34a43f0, &[provider, v, i, m], &[], &[])?;
    let [begin, end] = g.read::<[u64; 2]>(wrapper + 0x30)?;
    if end.checked_sub(begin) != Some(8) {
        return Err(INVALID);
    }
    let geom = g.read::<u64>(g.read::<u64>(begin)? + 0x10)?;
    g.call(0x36ce110, &[geom], &[], &[])?;
    if g.reg_bits(35)? != body {
        return Err(INVALID);
    }
    let car = b.allocate(0x6480)?;
    let spline = g.read::<u64>(w.track + 0x80)? + 0xf8;
    let near = b.allocate(4)?;
    g.write(near, -1i32)?;
    g.write(car + 0xf10, wrapper)?;
    g.write(car + 0xf48, w.engine)?;
    g.write(car + 0x6008, g.read::<f64>(spline + 0x70)?)?;
    g.write(car + 0x14, 1f32)?;
    for off in [0x8d0, 0x8d8, 0x8dc, 0x8e0, 0x8e4, 0x8e8] {
        g.write(car + off, g.read::<f32>(provider + 0x78 + off - 0x20)?)?;
    }
    let position_method = g
        .read::<u64>(g.read::<u64>(wrapper)? + 0xc8)?
        .checked_sub(GAME)
        .ok_or(INVALID)?;
    let view = Opponent {
        car,
        wrapper,
        body,
        spline,
        near,
        xyz: b.allocate(24)?,
        profile: b.allocate(128)?,
        matrix: b.allocate(128)?,
        position_method,
        last: [0.; 3],
        has_last: 0,
    };
    Ok(Remote {
        provider,
        view,
        model,
        last: w.tick,
        stamp: u32::from_le_bytes(raw[3..7].try_into().unwrap()),
        seq: raw[2].wrapping_sub(1),
    })
}
pub(super) type Record = [u8; 63];
// Check both clocks. A delayed report can arrive on the current step.
fn recent(tick: u64, received: u64, now: f64, stamp: u32) -> bool {
    let delta = (now.round_ties_even() as i64 as u32).wrapping_sub(stamp) as i32;
    tick.checked_sub(received).is_some_and(|age| age <= 40) && delta.unsigned_abs() <= 100
}

fn valid(raw: &Record, now: f64) -> bool {
    let stamp = u32::from_le_bytes(raw[3..7].try_into().unwrap());
    let delta = (now.round_ties_even() as i64 as u32).wrapping_sub(stamp) as i32;
    delta.unsigned_abs() <= 2000
        && raw[9..45]
            .as_chunks::<4>()
            .0
            .iter()
            .all(|v| f32::from_le_bytes(*v).abs() < 20000.)
}
impl Traffic {
    pub fn new(data: &Path) -> Self {
        Self {
            model_dir: data.join("opponent-models").join(GAME_HASH),
            ..Self::default()
        }
    }

    pub fn poll(
        &mut self,
        w: &mut Simulator,
        owned: &[u16],
        models: &BTreeMap<u16, u8>,
        records: &mut BTreeMap<u16, Record>,
        now: f64,
    ) -> Result<()> {
        if records.is_empty() && self.live.is_empty() {
            return Ok(());
        }
        let mut changed = false;
        let stale: Vec<_> = self
            .live
            .iter()
            .filter(|(slot, p)| {
                owned.contains(slot) || models.get(slot) != Some(&p.model) || w.tick - p.last > 800
            })
            .map(|(&slot, _)| slot)
            .collect();
        for slot in stale {
            let p = self.live.remove(&slot).ok_or(INVALID)?;
            w.g.call(0x34a3aa0, &[p.provider], &[], &[])?;
            changed = true;
        }
        let mut builder = WorldBuilder::new(w.g.vm, GAME, w.heap)?;
        for (slot, raw) in std::mem::take(records) {
            if owned.contains(&slot) || !valid(&raw, now) {
                continue;
            }
            let Some(&model) = models.get(&slot) else {
                continue;
            };
            if self.scratch == 0 {
                self.scratch = builder.allocate(0x1000)?;
                w.g.write(self.scratch + 0x480 + 0x6e0, w.engine)?;
            }
            if !self.live.contains_key(&slot) && owned.len() + self.live.len() < 64 {
                if let std::collections::btree_map::Entry::Vacant(v) = self.shapes.entry(model) {
                    let Some(s) = Shape::load(&mut builder, w, model, &self.model_dir)? else {
                        self.unknown += 1;
                        continue;
                    };
                    v.insert(s);
                }
                let p = create(w, &mut builder, &self.shapes[&model], &raw, slot, model)?;
                self.live.insert(slot, p);
                changed = true;
            }
            let Some(p) = self.live.get_mut(&slot) else {
                continue;
            };
            if !(1..128).contains(&raw[2].wrapping_sub(p.seq)) {
                continue;
            }
            unsafe {
                check(crate::bridge_receive(
                    w.g.vm,
                    GAME,
                    w.engine,
                    self.scratch,
                    self.scratch + 0x480,
                    slot,
                    now,
                    &raw,
                ))?;
            }
            p.last = w.tick;
            p.stamp = u32::from_le_bytes(raw[3..7].try_into().unwrap());
            p.seq = raw[2];
            self.received += 1;
        }
        if changed {
            let views = self
                .live
                .values()
                .map(|r| (r.view.car, r.view.body))
                .collect();
            w.adapters.as_mut().ok_or(INVALID)?.set_remote(
                &w.g,
                w.engine,
                self.scratch + 0xc00,
                views,
            )?;
        }
        Ok(())
    }
    pub fn bodies(&self) -> impl Iterator<Item = u64> + '_ {
        self.live.values().map(|p| p.view.body)
    }
    pub(super) fn recent_body(&self, id: u16, tick: u64, now: f64) -> Option<u64> {
        let r = self.live.get(&id)?;
        recent(tick, r.last, now, r.stamp).then_some(r.view.body)
    }
    pub fn active(&self) -> bool {
        !self.live.is_empty()
    }
    pub fn contacts(&mut self, w: &Simulator) -> Result<Vec<(i32, u16)>> {
        let adapter = w.adapters.as_ref().ok_or(INVALID)?;
        if self.contact_epoch != adapter.contact_epoch {
            // Both axes of the contact matrix are indexed by roster position.
            self.contact_epoch = adapter.contact_epoch;
            self.counts.clear();
            self.changes = 0;
        }
        let base = adapter.contact_base();
        let changes = w.g.read::<u64>(base)?;
        let mut out = Vec::new();
        if changes != self.changes {
            self.changes = changes;
            let members = w.members.as_ref().ok_or(INVALID)?;
            let active = w.drivers.keys().copied().filter(|&id| members.active(id));
            for (i, id) in active.enumerate() {
                let row = w.g.read::<[u32; 64]>(base + 20 + i as u64 * 256)?;
                for (j, &other) in self.live.keys().enumerate() {
                    let key = (id, other);
                    let (count, last) = self.counts.get(&key).copied().unwrap_or_default();
                    if row[j] != count {
                        if last == 0 || w.tick - last > 40 {
                            out.push(key);
                            self.reported += 1;
                        }
                        self.counts.insert(key, (row[j], w.tick));
                    }
                }
            }
        }
        Ok(out)
    }
    pub fn refresh(&mut self, w: &Simulator) -> Result<()> {
        for p in self.live.values_mut() {
            unsafe {
                check(crate::bridge_refresh(w.g.vm, GAME, &mut p.view))?;
            }
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reject_old_reports_and_old_bodies_during_formation() {
        assert!(recent(90, 50, 50., u32::MAX - 49));
        assert!(!recent(90, 90, 50., u32::MAX - 50));
        assert!(!recent(91, 50, 50., 50));
        assert!(!recent(90, 91, 50., 50));
        assert!(!recent(90, 90, 50., 151));
    }

    #[test]
    fn optional_models_use_the_portable_data_tree() {
        let data = Path::new("portable/data");
        assert_eq!(
            Traffic::new(data).model_dir,
            data.join("opponent-models").join(GAME_HASH)
        );
    }
    #[test]
    fn timing_wrap_and_finite_position() {
        let mut raw = [0; 63];
        raw[3..7].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(valid(&raw, 0.));
        assert!(!valid(&raw, 5000.));
        raw[9..13].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(!valid(&raw, 0.));
    }
}

#[cfg(test)]
mod integration {
    use super::*;
    #[test]
    #[ignore = "Requires local game installation and the user's scene"]
    fn external_driver_is_perceived_then_removed() {
        check_opponent(None);
    }

    #[test]
    #[ignore = "Requires the local Misano profile, garage and opponent models"]
    fn external_driver_after_speed_check() {
        check_opponent(Some(super::super::preflight::Preflight::default()));
    }

    fn moving_field(
        mut preflight: Option<&mut super::super::preflight::Preflight>,
    ) -> Box<Simulator> {
        let get = |key| PathBuf::from(std::env::var_os(key).unwrap());
        let mut w = Simulator::open(&get("ACC_BOT_TEST_GAME")).unwrap();
        w.scene(&get("ACC_BOT_TEST_SCENE")).unwrap();
        for id in [1, 2, 8] {
            w.build_driver(id, preflight.as_deref_mut()).unwrap();
        }
        w.restore_field(&get("ACC_BOT_TEST_CHECKPOINT")).unwrap();
        if preflight.is_some() {
            w.garage_reference(&get("ACC_BOT_TEST_GARAGE")).unwrap();
        }
        w.accelerate().unwrap();
        w.prepare_governor().unwrap();
        let ticks = if preflight.is_some() { 960 } else { 80 };
        for _ in 0..ticks {
            w.step().unwrap();
        }
        w
    }

    #[test]
    #[ignore = "Requires the local game installation and the Misano scene and rolling checkpoint"]
    fn external_motion_follows_the_car_without_a_large_lead_or_delay() {
        let _world = super::super::OFFLINE_WORLD
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let mut w = moving_field(None);
        w.set_member(2, false).unwrap();
        w.set_member(8, false).unwrap();
        let model = w.models[&2]["carModel"].as_u64().unwrap() as u8;
        let models = BTreeMap::from([(23, model)]);
        let mut traffic = Traffic::default();
        // Use an isolated straight path. Each report gives the current position.
        // Vary the timestamp separately to simulate the server clock adjustment.
        let mut raw = [0u8; 63];
        raw[..2].copy_from_slice(&23u16.to_le_bytes());
        raw[13..17].copy_from_slice(&160f32.to_le_bytes());
        raw[17..21].copy_from_slice(&3000f32.to_le_bytes());
        raw[21..25].copy_from_slice(&(-std::f32::consts::FRAC_PI_2).to_le_bytes());
        raw[33..37].copy_from_slice(&40f32.to_le_bytes());
        for step in 0..3600 {
            let x = 2400. + 0.1 * step as f64;
            if step % 12 == 0 {
                let now = w.epoch.unwrap() + w.tick as f64 * 2.5;
                let age = match step / 1200 {
                    0 => 0.,
                    1 => [5., 15., 25., 35., 20.][step / 12 % 5],
                    _ => 30.,
                };
                raw[2] = (step / 12) as u8;
                raw[3..7].copy_from_slice(&((now - age).round() as u32).to_le_bytes());
                raw[9..13].copy_from_slice(&(x as f32).to_le_bytes());
                let mut records = BTreeMap::from([(23, raw)]);
                traffic
                    .poll(&mut w, &[1], &models, &mut records, now)
                    .unwrap();
            }
            if step % 4 == 0 {
                traffic.refresh(&w).unwrap();
            }
            // Let the provider settle for one second after each clock change.
            if step % 1200 >= 400 {
                let body = traffic.live[&23].view.body;
                let behind = x - w.g.read::<f64>(body + 0x138).unwrap();
                assert!(
                    (-0.4..=1.6).contains(&behind),
                    "step {step}, gap {behind} m"
                );
            }
            w.step().unwrap();
        }
        assert_eq!(traffic.received, 300);
    }

    fn check_opponent(mut preflight: Option<super::super::preflight::Preflight>) {
        let _world = super::super::OFFLINE_WORLD
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let get = |key| PathBuf::from(std::env::var_os(key).unwrap());
        let mut w = moving_field(preflight.as_mut());
        let stamp = w.epoch.unwrap() + w.tick as f64 * 2.5;
        let record = w.motion(2, 1, 23, 0, stamp.round() as u32).unwrap();
        let mut traffic = Traffic::new(&get("ACC_BOT_TEST_DATA"));
        if let Some(field) = preflight {
            let rolling = w.drivers.clone();
            field.finish(&mut w).unwrap();
            for (id, (car, original)) in rolling {
                let (assigned, fresh) = w.drivers[&id];
                assert_eq!(assigned, car);
                assert_ne!(fresh, original);
                assert_eq!(w.g.read::<u64>(car + 0x6230).unwrap(), fresh);
            }
            for id in [1, 8] {
                w.park(id, id as usize).unwrap();
            }
            w.set_member(1, true).unwrap();
            w.depart(1).unwrap();
        } else {
            w.set_member(2, false).unwrap();
            w.set_member(8, false).unwrap();
        }
        let model = w.models[&2]["carModel"].as_u64().unwrap() as u8;
        // The server inserts the two-byte ping after the timestamp on relay.
        // A client motion datagram is not a server body record.
        let mut raw = [0u8; 63];
        raw[..7].copy_from_slice(&record[3..10]);
        raw[9..].copy_from_slice(&record[10..64]);
        assert!(valid(&raw, stamp));
        for expected in [model, 35, 0] {
            let mut incoming = BTreeMap::from([(23u16, raw)]);
            traffic
                .poll(
                    &mut w,
                    &[1],
                    &BTreeMap::from([(23, expected)]),
                    &mut incoming,
                    stamp,
                )
                .expect("spawn and receive remote body");
            assert_eq!(
                traffic.live.len(),
                1,
                "model {expected}, missing {}",
                traffic.unknown
            );
            let count = || w.adapters.as_ref().unwrap().view_count(&w.g).unwrap();
            let before = count();
            for _ in 0..80 {
                traffic.refresh(&w).expect("update driving view");
                w.step().expect("simulate with opponent");
            }
            let after = w.adapters.as_ref().unwrap().view_count(&w.g).unwrap();
            assert!(after > before);
            // Membership commands can finish between two network polls.
            // An external car is still present when the next control call runs.
            for active in [true, false, true, false] {
                w.set_member(8, active).unwrap();
                for _ in 0..16 {
                    w.step()
                        .expect("physics after roster change with a remote driver");
                }
                let adapter = w.adapters.as_ref().unwrap();
                assert_eq!(
                    adapter.roster_counts(&w.g).unwrap(),
                    [1 + u32::from(active), 1]
                );
                traffic.contacts(&w).unwrap();
                assert_eq!(traffic.contact_epoch, adapter.contact_epoch);
            }
            let after = w.adapters.as_ref().unwrap().view_count(&w.g).unwrap();
            traffic
                .poll(&mut w, &[1], &BTreeMap::new(), &mut BTreeMap::new(), stamp)
                .unwrap();
            assert!(traffic.live.is_empty());
            for _ in 0..10 {
                w.step().unwrap();
            }
            assert_eq!(
                after,
                w.adapters.as_ref().unwrap().view_count(&w.g).unwrap()
            );
            raw[2] = raw[2].wrapping_add(1);
        }
    }
}
