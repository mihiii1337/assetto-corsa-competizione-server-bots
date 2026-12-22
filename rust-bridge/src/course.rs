//! Observe the contact state from the same physics sample as the timing crossing.
use super::{status, Guest, INVALID};
use std::ffi::c_void;

#[cfg(test)]
mod support_tests;

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Material {
    pub(crate) address: u64,
    pub(crate) category: u32,
    pub(crate) course: u8,
    pub(crate) pit: u8,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Wheel {
    material: Material,
    load: f32,
}

#[repr(C)]
#[derive(Default)]
pub struct Course {
    pub(crate) position: f32,
    offset: f32,
    left: f32,
    right: f32,
    pub(crate) reason: u32,
    pub(crate) location: u32,
    has_evidence: u32,
    wheels: [Wheel; 4],
}

fn outside_width(s: &Course) -> bool {
    s.offset <= -s.left || s.offset >= s.right
}

impl Material {
    fn is_road(self) -> bool {
        self.address != 0 && self.category == 1 && self.course == 1 && self.pit == 0
    }
}

impl Course {
    fn valid_width(&self) -> bool {
        self.left.is_finite()
            && self.right.is_finite()
            && self.offset.is_finite()
            && self.left.min(self.right) > 0.
    }

    fn clear_of_edges(&self) -> bool {
        self.left + self.offset >= 2. && self.right - self.offset >= 2.
    }

    pub(crate) fn inside_road(&self) -> bool {
        matches!(self.reason, 1 | 3)
            && self.clear_of_edges()
            && self.wheels.iter().all(|wheel| wheel.material.is_road())
    }

    pub(crate) fn loaded_materials(&self) -> Option<[u64; 4]> {
        self.wheels
            .iter()
            .all(|wheel| wheel.load.is_finite() && wheel.load > 0.)
            .then(|| self.wheels.map(|wheel| wheel.material.address))
    }

    // A null contact is distinct from an unknown material or a failed read.
    // Only a complete observation reaches verdict() and sets has_evidence.
    pub(crate) fn one_absent_contact(&self, before: [u64; 4]) -> bool {
        if self.has_evidence == 0
            || !self.valid_width()
            || !self.clear_of_edges()
            || self.loaded_materials().is_none()
        {
            return false;
        }
        let mut absent = 0;
        for (wheel, expected) in self.wheels.iter().zip(before) {
            let m = wheel.material;
            if m.address == 0 && m.category == 0 && m.course == 0 && m.pit == 0 {
                absent += 1;
            } else if !m.is_road() || m.address != expected {
                return false;
            }
        }
        absent == 1
    }

    pub(crate) fn has_load(&self) -> bool {
        self.wheels.iter().any(|wheel| wheel.load > 0.)
    }
}

impl Course {
    pub(crate) fn limit_reason(&self) -> Option<&'static str> {
        (self.reason == 4).then(|| {
            if outside_width(self) {
                "Outside the measured width"
            } else {
                "Fewer than two loaded tyres on the road"
            }
        })
    }
}

fn verdict(s: &Course) -> u32 {
    if !s.valid_width() {
        return 2;
    }
    if outside_width(s) {
        return 4;
    }
    let (mut supported, mut legal) = (0, 0);
    for wheel in s.wheels {
        let m = wheel.material;
        if !wheel.load.is_finite() || wheel.load < 0. {
            return 2;
        }
        if m.address == 0 {
            if wheel.load > 0. {
                return 2;
            }
            continue;
        }
        if !matches!(m.category, 1 | 2) || m.course > 1 || m.pit > 1 {
            return 2;
        }
        if m.pit == 1 {
            return 5;
        }
        if wheel.load > 0. {
            supported += 1;
            if m.category == 1 && m.course == 1 {
                legal += 1;
            }
        }
    }
    if supported < 2 {
        3
    } else if legal >= 2 {
        1
    } else {
        4
    }
}

/// The caller provides a sorted material table and a writable Course result.
#[no_mangle]
pub unsafe extern "C" fn bridge_course(
    vm: *mut c_void,
    base: u64,
    car: u64,
    driver: u64,
    save_index: i32,
    materials: *const Material,
    count: usize,
    out: *mut Course,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        let s = out.as_mut().ok_or(INVALID)?;
        if count > 4096 || (count > 0 && materials.is_null()) {
            return Err(INVALID);
        }
        let table = if count == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(materials, count)
        };
        // One read keeps the position, wheel loads and current driver on the same tick.
        const START: usize = 0x1540;
        let block = g.read::<[u8; 0x6238 - START]>(car + START as u64)?;
        let u64_at =
            |a: usize| u64::from_le_bytes(block[a - START..a - START + 8].try_into().unwrap());
        let f32_at =
            |a: usize| f32::from_le_bytes(block[a - START..a - START + 4].try_into().unwrap());
        *s = Course {
            position: f32_at(0x5ff8),
            reason: 2,
            ..Course::default()
        };
        if save_index <= 0 || driver == 0 || driver != u64_at(0x6230) {
            return Ok(());
        }
        for (i, wheel) in s.wheels.iter_mut().enumerate() {
            let tyre = START + 0x1040 * i;
            let address = u64_at(tyre + 0x4c8);
            if address != 0 {
                let Ok(index) = table.binary_search_by_key(&address, |m| m.address) else {
                    return Ok(());
                };
                wheel.material = table[index];
            }
            wheel.load = f32_at(tyre + 0x2a4);
        }
        let first_pit = s.wheels[0].material.pit;
        if first_pit <= 1
            && s.wheels.iter().all(|w| {
                w.material.address != 0
                    && w.load.is_finite()
                    && w.load > 0.
                    && w.material.pit == first_pit
            })
        {
            s.location = 1 + u32::from(first_pit);
        }
        s.offset = f32_at(0x6000);
        s.left = f32_at(0x6010);
        s.right = f32_at(0x6014);
        s.reason = verdict(s);
        s.has_evidence = u32::from(s.reason != 1);
        Ok(())
    })())
}

#[test]
fn distinguish_width_from_surface_without_changing_the_verdict() {
    let mut s = Course {
        left: 4.,
        right: 5.,
        ..Course::default()
    };
    for wheel in &mut s.wheels {
        wheel.load = 1.;
        wheel.material.address = 1;
        wheel.material.category = 1;
    }
    s.wheels[0].material.course = 1;
    s.reason = verdict(&s);
    assert_eq!(s.reason, 4);
    assert_eq!(
        s.limit_reason(),
        Some("Fewer than two loaded tyres on the road")
    );
    for edge in [-4., 5.] {
        s.offset = edge;
        s.reason = verdict(&s);
        assert_eq!(s.reason, 4);
        assert_eq!(s.limit_reason(), Some("Outside the measured width"));
    }
    s.offset = 0.;
    s.wheels[1].material.course = 1;
    s.reason = verdict(&s);
    assert_eq!(s.reason, 1);
    assert_eq!(s.limit_reason(), None);
    for wheel in &mut s.wheels {
        wheel.load = 0.;
    }
    s.reason = verdict(&s);
    assert_eq!(s.reason, 3);
    assert_eq!(s.limit_reason(), None);
}

#[test]
fn keep_road_evidence_with_two_loaded_tyres_and_reject_the_pit_lane() {
    use crate::clock::{bridge_clock_observe, Clock, Crossing, Sample};
    let mut road = Course {
        left: 4.,
        right: 4.,
        ..Course::default()
    };
    for wheel in &mut road.wheels {
        wheel.material.address = 1;
        wheel.material.category = 1;
        wheel.material.course = 1;
        wheel.load = 1.;
    }
    let mut clock = Clock::new([0.33, 0.71, 0.99], 100.).unwrap();
    let mut events = [Crossing::default(); 3];
    for (serial, position) in [(1, 0.988), (2, 0.992), (3, 0.995), (4, 0.998)] {
        if serial == 3 {
            road.wheels[2].load = 0.;
            road.wheels[3].load = 0.;
        }
        if serial == 4 {
            road.wheels[0].material.pit = 1;
        }
        let sample = Sample {
            serial,
            position,
            time: serial as f64 * 10.,
            reason: verdict(&road),
            ..Sample::default()
        };
        assert!(unsafe { bridge_clock_observe(&mut clock, &sample, &mut events) } >= 0);
        assert_eq!(
            clock.lap_start().is_some() && clock.eligible_at(serial),
            matches!(serial, 2 | 3)
        );
    }
}
