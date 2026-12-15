# Standalone driver

Use `driver --field` to test a start and timed laps with 1 to 24 cars. A local program supplies the grid and the clock. The driver uses the same Rust vehicle model as the offline viewer. The command does not open a network connection or send results to a lobby.

## Drive two cars

[Build the standalone driver](../BUILDING.md#build-the-standalone-driver). Run the following example in PowerShell 7 from the repository root. Leave the live driver in the Windows package in its original folder.

```powershell
$driver = '.\target\field\release\driver.exe'
$frames = & {
    '{"op":"grid","epoch":1,"cars":[{"number":720,"slot":24},{"number":6,"slot":3}],"releaseMs":3000,"greenMs":7000}'
    1..95 | ForEach-Object { '{"op":"advance","epoch":1,"ticks":400}' }
} | & $driver --field | ForEach-Object { $_ | ConvertFrom-Json }

$frames[0,3,4,7,8,95] | Select-Object tick, phase, stampMs
$frames | ForEach-Object { $_.laps } | Format-Table number, slot, elapsedMs, sectorsMs, valid
```

The driver starts both cars on **Mixed**. It leaves the other 22 slots empty. For this short test the cars wait three seconds and drive in formation for four seconds. Each car completes one timed lap in the 95 simulated seconds.

To use your own road shape, replace `--field` with `--field .\positions.csv 640`. In this example, the recording crosses the straight at 640 m twice. Select a suitable distance for your file. Use the [400 Hz position format](../simulator/README.md#run-a-race-on-a-closed-circuit). The maximum file size is 24 MiB. The file can contain up to 400,000 positions. The driver calculates local timing lines.

## Run on Linux

Use a recent stable Rust toolchain on Linux x86-64. Run these commands from the repository root.

```sh
cargo build --manifest-path rust-bridge/Cargo.toml --no-default-features --locked --release --bin driver --target-dir target/field
target/field/release/driver --self-test
printf '%s\n' '{"op":"grid","epoch":1,"cars":[{"number":6,"slot":3}],"releaseMs":0,"greenMs":7000}' '{"op":"advance","epoch":1,"ticks":400}' | target/field/release/driver --field
```

The second reply shows tick 400 and phase `formation`. This check only runs the standalone driver.

## Start in the pits

Build the current source for this test. Preview 8 accepts race grids only. Run the following commands in PowerShell 7 from the repository root. Use the same driver path as in the two-car example.

```powershell
$driver = '.\target\field\release\driver.exe'
& {
    '{"op":"pits","session":"practice","epoch":1,"releaseMs":0,"cars":[{"number":6,"slot":2}]}'
    '{"op":"join","epoch":1,"car":{"number":76,"slot":24}}'
    1..155 | ForEach-Object { '{"op":"advance","epoch":1,"ticks":400}' }
    '{"op":"leave","epoch":1,"number":76}'
    '{"op":"pits","session":"qualifying","epoch":2,"releaseMs":1000,"cars":[{"number":76,"slot":24},{"number":6,"slot":2}]}'
    1..155 | ForEach-Object { '{"op":"advance","epoch":2,"ticks":400}' }
    '{"op":"grid","epoch":3,"releaseMs":3000,"greenMs":109800,"cars":[{"number":76,"slot":1},{"number":6,"slot":8}]}'
    1..180 | ForEach-Object { '{"op":"advance","epoch":3,"ticks":400}' }
} | & $driver --field | ForEach-Object {
    $frame = $_ | ConvertFrom-Json
    if (!$frame.ok) { throw $frame.error }
    foreach ($lap in $frame.laps) {
        [pscustomobject]@{ Session = $frame.session; Car = $lap.number; Slot = $lap.slot; TimeMs = $lap.elapsedMs }
    }
}
```

Expect a lap for each car in each session. The caller sets the session duration and supplies a new list at each change. A slot identifies a pit box in practice and qualifying. It identifies a grid position in the race. The driver preserves gaps in the list of positions. It never uses the qualifying order to change the supplied grid.

The local pit lane is on the right of the circuit. Its 24 boxes are 8 m apart. The simulator uses the same layout on Mixed and on a local recording. It uses the recording for road shape and slope only. The layout does not reproduce the pit boxes, walls or limits of a real circuit. A sharp turn near the boxes can prevent placement.

The car reports `stage` during practice and qualifying.

| Stage | Meaning |
| --- | --- |
| `pit` | The car waits in its box or drives along the lane. The pit speed limit is 60 km/h. |
| `outLap` | The car has passed the speed limit line. It checks returning traffic and can slow down before the paths meet. |
| `timed` | After joining the circuit, the car has crossed the timing line in the forward direction. The next complete lap can set a best time. |

The exit route ends 135 m after the green signal on Mixed. It crosses the timing line at 100 m during the merge. This crossing cannot start a timed lap. The car must first return to the line on the circuit.

## Commands

Send one UTF-8 JSON object per line to standard input. Include the line ending in the limit of 8,192 bytes. Read one JSON reply per line from standard output. Close the input to stop the process. The simulation advances only when a command requests steps.

| Command | Required data | Effect |
| --- | --- | --- |
| `grid` | `epoch`, `cars`, `releaseMs`, `greenMs` | Start a new grid at tick zero. Clear all previous lap times. |
| `pits` | `epoch`, `session`, `cars`, `releaseMs` | Start `practice` or `qualifying` at tick zero. Clear all previous lap times. |
| `assign` | `epoch`, `cars` | Replace the complete list before release. Keep the current clock. |
| `join` | `epoch`, `car` | Add one car in an available box during practice or qualifying. |
| `leave` | `epoch`, `number` | Remove one car during practice or qualifying. The clock can run with no cars. |
| `advance` | `epoch`, `ticks` | Run 1 to 400 steps of 2.5 ms each. Return the last state and all lap events in the batch. |

- Use a positive integer for `epoch`. Increase it for each new session. Use the current value for all other commands.
- Start or replace a field with 1 to 24 cars. Read the results before removing a car. A new occupant of the same box starts at rest with no laps.
- Use a JSON object for each car. Give each car a different `number` from 1 to 999 and a different `slot` from 1 to 24. The driver keeps the input order.
- Give times as whole milliseconds from session entry. Use 0 to 3,600,000 for `releaseMs`. For a race, set `greenMs` at least 1,000 ms later and at most 3,600,000 ms from entry.
- Use the optional `startMs` on `grid` or `pits` to set the initial clock reading. Its range is 0 to 4,294,967,295. The default is zero. The clock returns to zero after 4,294,967,296 ms.

## Replies

A successful reply has `ok: true`, `session`, `epoch`, `tick`, `stampMs`, `phase`, `cars` and `laps`. The phase applies to the last completed step. The driver checks the clock at the start of each step. The initial phase is `hold`. In practice and qualifying it changes to `open` on the first step after release. In the two-car race example tick 1200 is still `hold`. Tick 1201 is `formation`. Tick 2801 is `green`.

Each car has a number, slot, position, speed, heading, wheel angles, engine speed, gear and control inputs. The distance `stationM` includes previous laps. The rear rows start at negative distances. The height `heightM` is relative to the green signal. The grade is the rise per horizontal metre.

In a race, only laps after green count. A car has a `completed` count and a `bestMs` value. This value is null until the first valid lap. Each lap event includes the number, slot, three sector times, elapsed time and validity. The `finishMs` value is the time from session entry. It includes the hold and does not wrap.

An invalid command returns `ok: false` and an error message. It leaves the clock and cars unchanged. A simulation error stops the current session. Send `grid` or `pits` with a higher epoch to start again.

## Run more laps

Continue to send `advance` commands with the same epoch. Do not send a new `grid` for each lap. The driver reuses the road on each lap. It keeps the vehicle state, wheel angles, total distance and timing for each car. A formation lap uses the same road. It does not count as a timed lap.

After green, the driver stays in the race until a new grid, a stop or an error. A return of the clock to zero does not start another formation lap. The driver rejects changes to the grid after release.

The caller decides when to stop. Read `completed` for each car. To test ten laps, continue until all cars have at least ten. A faster car can start another lap while the last car finishes. Read `laps` in every reply to keep all the results. The driver stores the best time for each car in memory.

The offline viewer still ends after two timed laps. The field command does not connect to a server. Contact or a wheel outside the road can stop the simulation.

## Check the results

To compare 24 cars with the offline viewer on **Mixed**, run the following test.

```powershell
cargo test --manifest-path .\rust-bridge\Cargo.toml --no-default-features --locked --profile release-test --lib independent::checks::mixed_field --target-dir .\target\field -- --ignored --nocapture
```

To test a full formation lap and ten timed laps with 24 cars, run the following test. It checks the approach speed, clock, sector times, lap sequence, distance and wheel angles. It prints a message each time the last car completes a lap.

```powershell
cargo test --manifest-path .\rust-bridge\Cargo.toml --no-default-features --locked --profile release-test --lib independent::checks::continuous::mixed --target-dir .\target\field -- --exact --ignored --nocapture
```
