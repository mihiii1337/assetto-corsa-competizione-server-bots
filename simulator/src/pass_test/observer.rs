//! Check the pass on a straight from the motion samples alone.
use server_bots_sim::{
    dynamics::{Vehicle, HZ, WHEEL_RADIUS},
    motion::Sample,
};

const OFFSET_M: f64 = 1.75;
const LANE_ERROR_M: f64 = 0.5;
const MIN_SPEED_MPS: f64 = 10.0;

#[derive(Debug, PartialEq)]
pub(super) struct Report {
    pub(super) pass_tick: u64,
    pub(super) return_tick: u64,
    pub(super) min_clearance_m: f64,
}

pub(super) struct Observer {
    slots: [u8; 2],
    previous: Option<[Sample; 2]>,
    pass_tick: Option<u64>,
    return_tick: Option<u64>,
    min_clearance_m: f64,
}

fn continuous(last: &Sample, car: &Sample) -> bool {
    let dx = car.center[0] - last.center[0];
    let dy = car.center[1] - last.center[1];
    let travel = (last.speed_mps + car.speed_mps) * 0.5 / f64::from(HZ);
    let from = last.wheel_centers();
    let to = car.wheel_centers();
    last.tick.checked_add(1) == Some(car.tick)
        && dx >= 0.
        && (dx.hypot(dy) - travel).abs() < 1e-4
        && (car.speed_mps - last.speed_mps).abs() < 0.1
        && (car.yaw_rad - last.yaw_rad).abs() < 0.01
        && (0..4).all(|i| {
            let distance = (to[i][0] - from[i][0]).hypot(to[i][1] - from[i][1]);
            let rolled = (car.wheel_rad[i] - last.wheel_rad[i]) * WHEEL_RADIUS;
            rolled >= 0. && (rolled - distance).abs() < 1e-8
        })
}

// Project the 4.8 m by 2 m body onto the road axes, including yaw.
fn reach(yaw: f64) -> (f64, f64) {
    let body = Vehicle::default().body();
    let (s, c) = yaw.sin_cos();
    (
        body.half_length * c.abs() + body.half_width * s.abs(),
        body.half_width * c.abs() + body.half_length * s.abs(),
    )
}

impl Observer {
    pub(super) fn new(leader: u8, chaser: u8) -> Self {
        Self {
            slots: [leader, chaser],
            previous: None,
            pass_tick: None,
            return_tick: None,
            min_clearance_m: f64::INFINITY,
        }
    }

    pub(super) fn observe(&mut self, samples: &[Sample]) -> Result<(), String> {
        let [a, b] = samples else {
            return Err("expected two cars".into());
        };
        let (lead, chase) = if a.slot == self.slots[0] {
            (a, b)
        } else {
            (b, a)
        };
        if [lead.slot, chase.slot] != self.slots || lead.tick != chase.tick {
            return Err("incorrect slots or different sample times".into());
        }
        let tick = lead.tick;
        let side = if lead.slot % 2 == 1 { 1. } else { -1. };
        let lane = side * OFFSET_M;
        let dx = chase.center[0] - lead.center[0];
        let (lx, ly) = reach(lead.yaw_rad);
        let (cx, cy) = reach(chase.yaw_rad);
        if let Some([last_lead, last_chase]) = &self.previous {
            if !continuous(last_lead, lead) || !continuous(last_chase, chase) {
                return Err(format!("motion discontinuity at tick {tick}"));
            }
        } else if tick != 0
            || !dx.is_finite()
            || dx >= -(lx + cx)
            || [lead, chase].iter().any(|car| {
                car.center[1] != lane
                    || car.yaw_rad != 0.
                    || car.speed_mps != 0.
                    || car.wheel_rad != [0.; 4]
            })
        {
            return Err("incorrect standing start".into());
        }
        if (lead.center[1] - lane).abs() > LANE_ERROR_M
            || chase.center[1].abs() > OFFSET_M + LANE_ERROR_M
        {
            return Err(format!("car outside the lane limits at tick {tick}"));
        }

        let abreast = dx.abs() <= lx + cx;
        if (abreast || self.pass_tick.is_some())
            && (lead.speed_mps < MIN_SPEED_MPS || chase.speed_mps < MIN_SPEED_MPS)
        {
            return Err(format!("car too slow during the pass at tick {tick}"));
        }
        if abreast {
            // Keep the whole car in the other lane until its rear clears the leader.
            let clearance = side * (lead.center[1] - chase.center[1]) - ly - cy;
            if side * chase.center[1] + cy > 0. || clearance <= 0. {
                return Err(format!("insufficient lateral clearance at tick {tick}"));
            }
            self.min_clearance_m = self.min_clearance_m.min(clearance);
        }
        if dx > 0. {
            if self.pass_tick.is_none() && !abreast {
                return Err(format!("missed the change of order at tick {tick}"));
            }
            self.pass_tick.get_or_insert(tick);
        } else if self.pass_tick.is_some() {
            return Err(format!("chaser lost the lead at tick {tick}"));
        }
        let home = (chase.center[1] - lane).abs() <= LANE_ERROR_M;
        if dx > lx + cx && home && chase.yaw_rad.abs() < 0.02 {
            self.return_tick.get_or_insert(tick);
        } else if self.return_tick.is_some() && !home {
            return Err(format!("chaser left the lane again at tick {tick}"));
        }
        self.previous = Some([*lead, *chase]);
        Ok(())
    }

    pub(super) fn finish(&self) -> Result<Report, String> {
        Ok(Report {
            pass_tick: self.pass_tick.ok_or("chaser did not take the lead")?,
            return_tick: self
                .return_tick
                .ok_or("chaser did not return to its lane")?,
            min_clearance_m: self.min_clearance_m,
        })
    }
}
