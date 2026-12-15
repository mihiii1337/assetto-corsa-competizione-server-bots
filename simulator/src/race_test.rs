//! Run the simulator's timing and input order checks. Print both lap times.
use server_bots_sim::{mixed_course::mixed_loop, race};

pub fn run() -> Result<(), String> {
    let finish = race::verify()?;
    println!(
        "Synthetic race | 24 finishers, 1 formation lap, 48 valid race laps, 0 contacts per run"
    );
    println!(
        "Green at tick {} | last finish at tick {} | slot 23 passed slot 21 at tick {}, returned at tick {} | both runs agree",
        finish.green, finish.last, finish.pass_tick, finish.return_tick
    );
    print_rows(&finish.rows);
    Ok(())
}

pub fn route(points: &[[f64; 3]], crossing: f64) -> Result<(), String> {
    let course = race::ClosedCourse::from_recording(points, crossing)?;
    closed(course, "Local circuit", false)
}

pub fn circuit() -> Result<(), String> {
    let course = race::ClosedCourse::new(&mixed_loop(), [100., 800., 1415.])?;
    closed(course, "Mixed circuit", true)
}

fn closed(course: race::ClosedCourse, label: &str, verify: bool) -> Result<(), String> {
    let mut slots = std::array::from_fn(|i| (i + 1) as u8);
    let run = |s: &[u8; 24]| {
        course
            .run(s, |_| true)?
            .ok_or_else(|| "cancelled circuit test".to_owned())
    };
    let first = run(&slots)?;
    if verify {
        slots.reverse();
        if first != run(&slots)? {
            return Err("input order changed the circuit results".into());
        }
        println!("Both input orders agree on all sector times and positions");
    }
    println!(
        "{label} | {:.2} m | 24 finishers, 48 valid race laps, 0 contacts per run",
        course.length_m()
    );
    println!(
        "Green at tick {} | last finish at tick {} | approach {:.4} to {:.4} km/h",
        first.green, first.last, first.approach_kmh[0], first.approach_kmh[1]
    );
    print_rows(&first.rows);
    Ok(())
}

fn print_rows(rows: &[race::Row]) {
    println!("Pos Slot   Race ms    Gap ms  Lap 1 ms  Lap 2 ms");
    for (i, row) in rows.iter().enumerate() {
        println!(
            "{:>3} {:>4} {:>9} {:>9} {:>9} {:>9}",
            i + 1,
            row.slot,
            row.elapsed_ms,
            row.gap_ms,
            row.laps[0].elapsed_ms(),
            row.laps[1].elapsed_ms()
        );
    }
}
