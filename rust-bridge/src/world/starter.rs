//! Observe the stock starter without changing a car's motion or AI command.
use super::*;
use serde::Serialize;
use std::collections::BTreeMap;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Car {
    number: u32,
    car: u64,
    chassis: u64,
}
impl Car {
    pub(crate) fn owned(g: &Guest, number: u16, car: u64) -> Result<Self> {
        if car == 0 {
            return Err(INVALID);
        }
        let wrapper = g.read::<u64>(car + 0xf10)?;
        if wrapper == 0 {
            return Err(INVALID);
        }
        Ok(Self {
            number: number.into(),
            car,
            chassis: g.read(wrapper + 8)?,
        })
    }

    #[cfg(test)]
    pub(crate) fn engine_and_pedals(self, g: &Guest) -> Result<String> {
        let state = Condition::sample(g, self)?;
        let rpm = state.omega * 60. / std::f64::consts::TAU;
        Ok(format!(
            "Engine {rpm:.0} rpm, throttle {:.3}, brake {:.3}.",
            state.throttle, state.brake
        ))
    }
}
struct Condition {
    omega: f64,
    speed: f64,
    command: u8,
    ignition: bool,
    starter: bool,
    throttle: f64,
    brake: f64,
    fuel: f64,
    life: f64,
    up: f64,
}
impl Condition {
    fn sample(g: &Guest, c: Car) -> Result<Self> {
        if c.car == 0 || c.chassis == 0 || c.number > 999 {
            return Err(INVALID);
        }
        let wrapper = g.read::<u64>(c.car + 0xf10)?;
        if wrapper == 0 || g.read::<u64>(wrapper + 8)? != c.chassis {
            return Err(INVALID);
        }
        let [x, y, z] = g.read::<[f64; 3]>(c.chassis + 0x1d8)?;
        let [throttle, brake] = g.read::<[f32; 2]>(c.car + 0xf64)?;
        let state = Self {
            omega: g.read::<f64>(c.car + 0x1068)?.abs(),
            speed: x.hypot(y).hypot(z),
            command: g.read(c.car + 0x63c0)?,
            ignition: g.read::<u8>(c.car + 0x1244)? != 0,
            starter: g.read::<u8>(c.car + 0x1182)? != 0,
            throttle: throttle.into(),
            brake: brake.into(),
            fuel: g.read(c.car + 0x63c8)?,
            life: g.read(c.car + 0x1188)?,
            up: g.read(c.chassis + 0x180)?,
        };
        if [
            state.omega,
            state.speed,
            state.throttle,
            state.brake,
            state.fuel,
            state.life,
            state.up,
        ]
        .iter()
        .any(|v| !v.is_finite())
        {
            return Err(INVALID);
        }
        Ok(state)
    }
}
#[derive(Default)]
struct Watch {
    stationary: Option<f64>,
    stalled: Option<f64>,
    attempted: bool,
}
impl Watch {
    fn observe(&mut self, s: &Condition, now: f64, rolling: bool) -> (Option<f64>, bool) {
        let stopped = if s.speed <= 1. {
            let age = now - *self.stationary.get_or_insert(now);
            (age >= 2500.).then_some(age)
        } else {
            self.stationary = None;
            None
        };
        if !s.starter && s.omega > 50. && s.speed > 2. {
            self.attempted = false;
        }
        let can_start = !self.attempted
            && s.omega <= 2.
            // A car can roll down a slope after an engine stop. Keep the
            // stationary threshold for all other callers and for reports.
            && s.speed <= if rolling { 12. } else { 1. }
            && matches!(s.command, 1 | 2)
            && s.ignition
            && s.life > 0.
            && s.fuel > 0.
            && s.up >= 0.75
            && !s.starter;
        let start = if can_start {
            now - *self.stalled.get_or_insert(now) >= 2500. && s.throttle > 0.1 && s.brake < 0.5
        } else {
            self.stalled = None;
            false
        };
        (stopped, start)
    }
}
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) struct Observation {
    seconds: f64,
    rpm: i64,
    command: u8,
    ignition: bool,
    starter: bool,
    throttle: f64,
    brake: f64,
    fuel_litres: f64,
    engine_life: f64,
    chassis_up: f64,
    running_under_load: bool,
}
fn rounded(n: f64, scale: f64) -> f64 {
    (n * scale).round_ties_even() / scale
}
#[derive(Default, Serialize)]
pub struct Starters {
    #[serde(skip)]
    watch: BTreeMap<u32, Watch>,
    pub(crate) requests: BTreeMap<u32, u64>,
    pub(crate) stationary: BTreeMap<u32, Observation>,
}
impl Starters {
    // The starter can raise the reported speed before the engine runs.
    // Keep the attempt until Watch sees the engine run under its own power.
    pub(crate) fn track_engine(&self, number: u16, low_rpm: bool) -> bool {
        low_rpm
            || self
                .watch
                .get(&u32::from(number))
                .is_some_and(|w| w.attempted)
    }

    pub(crate) fn forget(&mut self, n: u16) {
        self.watch.remove(&u32::from(n));
        self.stationary.remove(&u32::from(n));
    }
    pub(crate) fn update(&mut self, g: &Guest, now: f64, cars: &[Car]) -> Result<()> {
        self.update_with_rolling(g, now, cars, &BTreeSet::new())
    }

    pub(crate) fn update_with_rolling(
        &mut self,
        g: &Guest,
        now: f64,
        cars: &[Car],
        rolling: &BTreeSet<u32>,
    ) -> Result<()> {
        if !now.is_finite() {
            return Err(INVALID);
        }
        let mut seen = BTreeSet::new();
        let mut samples = Vec::with_capacity(cars.len());
        for &car in cars {
            if !seen.insert(car.number) {
                return Err(INVALID);
            }
            samples.push((car, Condition::sample(g, car)?));
        }
        self.watch.retain(|number, _| seen.contains(number));
        self.stationary.clear();
        for (car, state) in samples {
            let watch = self.watch.entry(car.number).or_default();
            let (stationary, start) = watch.observe(&state, now, rolling.contains(&car.number));
            if let Some(age) = stationary {
                self.stationary.insert(
                    car.number,
                    Observation {
                        seconds: rounded(age / 1000., 10.),
                        rpm: (state.omega * 60. / std::f64::consts::TAU).round_ties_even() as i64,
                        command: state.command,
                        ignition: state.ignition,
                        starter: state.starter,
                        throttle: rounded(state.throttle, 1000.),
                        brake: rounded(state.brake, 1000.),
                        fuel_litres: rounded(state.fuel, 100.),
                        engine_life: rounded(state.life, 100.),
                        chassis_up: rounded(state.up, 1000.),
                        running_under_load: state.omega > 50.
                            && state.throttle > 0.1
                            && state.brake < 0.5,
                    },
                );
            }
            if start {
                g.write(car.car + 0x1182, 1u8)?;
                watch.attempted = true;
                *self.requests.entry(car.number).or_default() += 1;
            }
        }
        Ok(())
    }
}
#[no_mangle]
pub extern "C" fn bridge_starters_new() -> *mut Starters {
    Box::into_raw(Box::default())
}
/// # Safety
/// The list and output belong to this simulation thread. The largest possible
/// diagnostic snapshot for 25 entrants fits in the required 16 KiB buffer.
#[no_mangle]
pub unsafe extern "C" fn bridge_starters_observe(
    s: &mut Starters,
    vm: *mut c_void,
    now: f64,
    cars: *const Car,
    n: usize,
    out: *mut u8,
    capacity: usize,
    used: &mut usize,
) -> i32 {
    status((|| {
        if n > 25 || (n > 0 && cars.is_null()) || out.is_null() || capacity < 16384 {
            return Err(INVALID);
        }
        let rows = if n == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(cars, n)
        };
        s.update(&Guest::new(vm, crate::installation::GAME)?, now, rows)?;
        let bytes = serde_json::to_vec(s).map_err(|_| INVALID)?;
        if bytes.len() > capacity {
            return Err(INVALID);
        }
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), out, bytes.len());
        *used = bytes.len();
        Ok(())
    })())
}
/// # Safety
/// Consume a handle returned by bridge_starters_new once.
#[no_mangle]
pub unsafe extern "C" fn bridge_starters_close(s: *mut Starters) {
    if !s.is_null() {
        drop(Box::from_raw(s));
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn keep_a_failed_attempt_when_cranking_raises_the_reported_speed() {
        let mut monitor = Starters::default();
        let mut car = Condition {
            omega: 25.,
            speed: 9.,
            command: 2,
            ignition: true,
            starter: true,
            throttle: 1.,
            brake: 0.,
            fuel: 39.,
            life: 1000.,
            up: 1.,
        };
        assert!(monitor.track_engine(22, true));
        assert!(!monitor.track_engine(22, false));
        monitor.watch.entry(22).or_default().attempted = true;
        assert!(!monitor.track_engine(23, false));
        assert!(monitor.track_engine(22, false));
        let watch = monitor.watch.get_mut(&22).unwrap();
        assert!(!watch.observe(&car, 1000., true).1);
        car.omega = 51.;
        assert!(!watch.observe(&car, 1500., true).1);
        assert!(watch.attempted);
        car.starter = false;
        car.omega = 0.;
        for t in [2000., 3000., 4000., 5000.] {
            assert!(!watch.observe(&car, t, true).1);
        }
        car.omega = 150.;
        assert!(!watch.observe(&car, 6000., true).1);
        assert!(!monitor.track_engine(22, false));
    }

    #[test]
    fn allow_one_start_while_coasting_without_reporting_a_stop() {
        let mut car = Condition {
            omega: 0.,
            speed: 9.5,
            command: 2,
            ignition: true,
            starter: false,
            throttle: 1.,
            brake: 0.,
            fuel: 39.,
            life: 1000.,
            up: 1.,
        };
        let mut watch = Watch::default();
        for t in [0., 3000.] {
            assert_eq!(watch.observe(&car, t, false), (None, false));
        }
        for t in [4000., 5000., 6000.] {
            assert_eq!(watch.observe(&car, t, true), (None, false));
        }
        assert_eq!(watch.observe(&car, 7000., true), (None, true));
        watch.attempted = true;
        assert_eq!(watch.observe(&car, 10000., true), (None, false));
        car.omega = 180.;
        assert_eq!(watch.observe(&car, 11000., true), (None, false));
        assert!(!watch.attempted);
        car.omega = 0.;
        car.speed = 12.;
        assert!(!watch.observe(&car, 12000., true).1);
        car.speed = 12.1;
        assert!(!watch.observe(&car, 15000., true).1);
        car.speed = 12.;
        assert!(!watch.observe(&car, 16000., true).1);
        car.brake = 0.7;
        assert!(!watch.observe(&car, 19000., true).1);
        car.brake = 0.;
        car.throttle = 0.;
        assert!(!watch.observe(&car, 20000., true).1);
        car.throttle = 1.;
        assert!(watch.observe(&car, 21000., true).1);
    }

    #[test]
    fn stationary_car_against_barrier_never_requests_the_starter() {
        let mut watch = Watch::default();
        let mut state = Condition {
            omega: 160.,
            speed: 0.,
            command: 2,
            ignition: true,
            starter: false,
            throttle: 0.44,
            brake: 0.,
            fuel: 23.2,
            life: 1000.,
            up: 1.,
        };
        for second in 0..120 {
            assert!(!watch.observe(&state, f64::from(second) * 1000., false).1);
        }
        state.omega = 0.;
        assert!(!watch.observe(&state, 120000., false).1);
        assert!(!watch.observe(&state, 122000., false).1);
        assert!(watch.observe(&state, 123000., false).1);
    }
    #[test]
    fn stalled_car_requires_intent_and_can_rearm_after_driving() {
        let mut w = Watch::default();
        let mut car = Condition {
            omega: 0.,
            speed: 0.,
            command: 2,
            ignition: true,
            starter: false,
            throttle: 1.,
            brake: 0.,
            fuel: 30.,
            life: 1000.,
            up: 1.,
        };
        assert_eq!(w.observe(&car, 0., false), (None, false));
        car.brake = 1.;
        assert_eq!(w.observe(&car, 2500., false), (Some(2500.), false));
        car.brake = 0.;
        assert!(w.observe(&car, 2600., false).1);
        w.attempted = true;
        assert!(!w.observe(&car, 6000., false).1);
        car.speed = 3.;
        car.omega = 51.;
        assert_eq!(w.observe(&car, 6500., false), (None, false));
        assert!(!w.attempted);
        car.speed = 0.;
        car.omega = 0.;
        car.fuel = 0.;
        assert!(!w.observe(&car, 7000., false).1 && !w.observe(&car, 10000., false).1);
    }
}
