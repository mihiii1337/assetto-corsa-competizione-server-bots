//! Use only the departure from an assigned box. A grid start does not arm this check.
#[derive(Default)]
pub(in crate::installation::simulator) struct Exit {
    saw_lane: bool,
    first_road: Option<[f64; 3]>,
}

impl Exit {
    pub(super) fn left_box(&self) -> bool {
        self.saw_lane
    }

    pub(super) fn clear(&mut self, location: u32, position: Option<[f64; 3]>) -> bool {
        self.saw_lane |= location == 2;
        // A mixed tyre sample cannot confirm the exit. Start the distance
        // check again when all four tyres are on the road.
        let Some(p) =
            position.filter(|p| self.saw_lane && location == 1 && p.iter().all(|x| x.is_finite()))
        else {
            self.first_road = None;
            return false;
        };
        let start = self.first_road.get_or_insert(p);
        // At COTA the reference cars accelerated about 1 m after all four
        // tyres left the pit surface. Time in a queue does not count.
        (p[0] - start[0]).hypot(p[2] - start[2]) >= 1.
    }
}

#[test]
fn require_the_lane_and_continuous_road_distance() {
    let mut exit = Exit::default();
    let at = |x| Some([x, 0., 0.]);
    assert!(!exit.clear(1, at(0.)));
    assert!(!exit.clear(1, at(30.)));
    assert!(!exit.left_box());
    assert!(!exit.clear(2, None));
    assert!(exit.left_box());
    for gap in [0, 2] {
        assert!(!exit.clear(1, at(0.)));
        assert!(!exit.clear(1, at(0.99)));
        assert!(!exit.clear(gap, None));
    }
    assert!(!exit.clear(1, at(13.)));
    assert!(!exit.clear(1, at(f64::NAN)));
    for _ in 0..500 {
        assert!(!exit.clear(1, at(30.)));
    }
    assert!(!exit.clear(1, Some([30., 18., 0.99])));
    assert!(exit.clear(1, Some([30., 18., 1.])));
}

#[test]
fn keep_the_limit_at_the_exit_until_the_car_moves_one_metre() {
    let mut exit = Exit::default();
    assert!(!exit.clear(2, None));
    for i in 0..=10 {
        let z = f64::from(i) * 0.1;
        assert_eq!(exit.clear(1, Some([5., 1., z])), i == 10);
    }
}
