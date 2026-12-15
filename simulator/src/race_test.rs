//! Run the simulator's timing and input order checks. Print both lap times.
use server_bots_sim::race;

pub fn run() -> Result<(), String> {
    let finish = race::verify()?;
    println!(
        "Synthetic race | 24 finishers, 1 formation lap, 48 valid race laps, 0 contacts per run"
    );
    println!(
        "Green at tick {} | last finish at tick {} | slot 23 passed slot 21 at tick {}, returned at tick {} | both runs agree",
        finish.green, finish.last, finish.pass_tick, finish.return_tick
    );
    println!("Pos Slot   Race ms    Gap ms  Lap 1 ms  Lap 2 ms");
    for (i, row) in finish.rows.iter().enumerate() {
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
    Ok(())
}
