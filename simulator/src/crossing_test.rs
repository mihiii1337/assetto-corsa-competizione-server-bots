//! Give two independent drivers equal approaches to the same crossing.
//! Neither driver receives the other driver's route or commands.
use server_bots_sim::{
    driver::{CircuitLine, Driver},
    dynamics::{Controls, Vehicle, HZ},
    field::Field,
};

fn car(axis: usize, speed: f64) -> Result<(Vehicle, Driver), String> {
    let mut start = [0.; 2];
    let mut end = [0.; 2];
    start[axis] = -300.;
    end[axis] = 500.;
    let line = CircuitLine::new(&[start, end])?;
    let mut vehicle = Vehicle::rolling(speed, if speed < 30. { 1 } else { 4 })?;
    vehicle.place(start[0], start[1], line.heading(0.));
    let driver = Driver::rolling(&line, 0., &vehicle)?;
    Ok((vehicle, driver))
}

#[derive(Debug, PartialEq)]
struct Passage {
    first: u32,
    second: u32,
    clearance: f64,
}

fn pair(speed: f64, swap: bool) -> Result<Passage, String> {
    let (a, mut east) = car(0, speed)?;
    let (b, mut north) = car(1, speed)?;
    let reach = a.body().half_length + b.body().half_width;
    let mut cars = vec![a, b];
    let i = usize::from(swap);
    let j = 1 - i;
    if swap {
        cars.reverse();
    }
    let mut field = Field::new(cars, vec![])?;
    let mut commands = [Controls::default(); 2];
    let mut clearance = f64::INFINITY;
    let (mut first, mut second) = (None, None);
    for tick in 1..=15 * HZ {
        commands[i] = east.controls(field.cars(), i, false)?;
        commands[j] = north.controls(field.cars(), j, false)?;
        if !field.step(&commands)?.is_empty() {
            return Err(format!("contact at tick {tick}"));
        }
        let x = field.cars()[i].state();
        let y = field.cars()[j].state();
        if x.y_m.abs() > 1e-6 || y.x_m.abs() > 1e-6 || x.speed_mps <= 0. || y.speed_mps <= 0. {
            return Err(format!("car stopped or left its line at tick {tick}"));
        }
        // For perpendicular cars, subtract one half length and one
        // half width on each axis before measuring the body clearance.
        clearance = clearance.min(
            (x.x_m.abs() - reach)
                .max(0.)
                .hypot((y.y_m.abs() - reach).max(0.)),
        );
        if y.y_m >= 0. {
            first.get_or_insert(tick);
        }
        if x.x_m >= 0. {
            second.get_or_insert(tick);
        }
        if x.x_m > 50. && y.y_m > 50. {
            let first = first.ok_or("missing north crossing")?;
            let second = second.ok_or("missing east crossing")?;
            if first >= second || clearance <= 0. {
                return Err("the car from the right did not clear the crossing first".into());
            }
            return Ok(Passage {
                first,
                second,
                clearance,
            });
        }
    }
    Err("cars did not clear the crossing in time".into())
}

pub fn run() -> Result<(), String> {
    for speed in [20., 50.] {
        let path = pair(speed, false)?;
        if path != pair(speed, true)? {
            return Err("input order changed the result at the crossing".into());
        }
        println!(
            "Start {speed} m/s | first {:.3} s, second {:.3} s | minimum clearance {:.3} m",
            f64::from(path.first) / f64::from(HZ),
            f64::from(path.second) / f64::from(HZ),
            path.clearance
        );
    }
    println!("Synthetic crossing | 2 drivers, 2 speeds, 2 input orders, 0 contacts");
    Ok(())
}
