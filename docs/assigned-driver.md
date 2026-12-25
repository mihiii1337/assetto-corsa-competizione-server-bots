# Standalone driver

Use `driver --field` to test a start and timed laps with 1 to 24 cars. A local program supplies the grid and requests steps. It can also ask the driver to [run in real time](#read-replies-in-real-time). The driver uses the same Rust vehicle model as the offline viewer. The command does not open a network connection or send results to a lobby.

## Check qualifying on a local server

The optional Rust test opens TCP and UDP connections to `127.0.0.1`. It uses the independent vehicle model. It does not need a game installation. The test stops when the server sends the race grid.

> [!WARNING]
> Use an isolated test server. Do not use a server that is registered with the public lobby. The test sends valid lap times.

1. Prepare the [local circuit files](#select-a-local-layout-by-server-id). Use the same network namespace for the test and the server.
2. Start a new ACCD test server. Set `registerToLobby` and `lanDiscovery` to 0. Set TCP port 49632 and UDP port 49631. Leave the driver password empty. Allow car model 35. Keep other clients off this server.
3. Start with qualifying. Set a race as the next session. For the example, use 8 slots or more, 5 minutes of qualifying and a short wait after qualifying. Allow time for the last car to leave the pits, complete the out lap and set a time. For a larger field or a longer circuit, increase the session duration. Keep the end of qualifying within 40 minutes of entry.
4. From the repository root, run these commands in PowerShell. Set the folder to the location of your files. Use 2 to 24 cars.

```powershell
$env:BOT_TEST_TRACK = 'brands_hatch'
$env:BOT_TEST_LAYOUTS = Join-Path $HOME 'tracks'
$env:BOT_TEST_CARS = '8'
cargo test --manifest-path rust-bridge/Cargo.toml --lib --locked --no-default-features --profile release-test independent::stream::loopback::private_qualifying -- --exact --ignored --nocapture
```

Use an absolute path for `BOT_TEST_LAYOUTS`. Keep the files outside Git. If the circuit has no sector positions, set `BOT_TEST_DISTANCES` to the three [timing distances](#select-a-local-layout-by-server-id) in metres. Use spaces between the numbers. Remove the variable before you change circuits.

Check that one test ran. Each car must leave the pit lane and receive motion from all the other cars. The server must send the same grid to each client. The grid must give the best time for each car in ascending order. Each car must complete at least one timed lap. Each reported lap must be valid. Check the saved results separately if you set `dumpLeaderboards` to 1.

The test uses one Rust field for all cars. It checks the relay of motion. It does not use the relayed positions to control the same cars a second time. Check the physical pit positions and the display in the game separately.

## Check a short formation on a local server

Start a fresh [isolated qualifying server](#check-qualifying-on-a-local-server). Keep lobby registration and LAN discovery off. Set `shortFormationLap` to 1, `formationLapType` to 3 and the pre-race wait to 30 seconds. Use one qualifying session and a race. Set the same environment variables as for the qualifying test.

Use one minute of qualifying to check the fallback grid. If you want the server to sort all cars by lap time, allow enough time for all cars to set a time. The short start test accepts cars without a qualifying time. Use the separate qualifying test to require a valid time for each car.

```powershell
cargo test --manifest-path rust-bridge/Cargo.toml --lib --locked --no-default-features --profile release-test independent::stream::loopback::private_short_start -- --exact --ignored --nocapture
```

Check that one test ran. Each car must receive the same grid. Each welcome must give the same [approach](#calculate-the-approach-for-a-short-formation). The test checks the slot of each car against the server grid. During formation, each client must receive motion from each other car.

The test samples speeds every 30 ms. No sample before green can exceed 70 km/h. The highest sample for the field must reach 69 km/h. Each car must move in the last sample before green. The field stops at green. The test waits up to two seconds for the other clients to receive the signal. It fails if the start takes more than five minutes after the grid arrives. Check timed race laps separately.

## Calculate the approach for a short formation

Build the current driver. Use a private test server with a short formation. The command reads the formation and green zones from the server welcome. It uses the length of the local centre line. A fixed approach distance can put the leader past the zone that the server checks before it gives green.

1. Use the same complete welcome as for `--assignment`. Keep the binary data in memory. Supply the data on standard input and close the input.
2. Run `driver --start-plan track_id folder`. Use the same ID and folder as for `--server-track`. If the layout needs timing distances, add `--timing start_m first_m second_m` to both commands.
3. Check the exit code. The command requires one event for the selected circuit. If a check fails, stop the start procedure. If you have more than one car, check that all replies agree.
4. Read `shortGreen` and `formationM` from the JSON reply. Start the field with `--short-green` and the value of `shortGreen`. Add `formationM` to the [race command](#use-a-server-grid-and-clock). Use the server grid for the slots.
5. If the reply includes `"staggered":true`, add `--staggered-grid` to the field command. The app does this automatically.
6. Send the schedule updates to the field. Only the server clock gives green. Calculate a new plan when the circuit changes.

For example, a test circuit has a length of 4,000 m. The formation zone starts at 0.75 of a lap. The green zone starts at 0.9375 and ends at 0.98. The reply is `{"shortGreen":0.9375,"formationM":320.0}`.

On the standard short grid at Circuit of the Americas, the signal is after the timing line. The Native Engine puts the first slot 168.5 m after the formation marker. The distance between rows is 14 m. Each even slot is 4.5 m behind the odd slot on the Native Engine path. This distance allows for different paths through the bend when two engines share the grid. Vacant slots stay in the grid.

The two columns are 5 m apart across the grid. In a bend, the Native Engine moves both columns up to 0.85 m towards the straight line between the ends of the grid. The columns return to the usual lanes within 40 m after the first slot. The full formation uses the original grid.

For other start plans the front row starts up to 8% of a lap before the green zone. The calculation uses the 5% margin in the ACCD formation check. The command rejects a front row outside the formation zone. The two lanes follow the local circuit line. The calculated positions can differ from the painted grid boxes. Do not use a short start plan for a full formation lap.

## Read a pit assignment

Build the current source to use `driver --assignment track_id`. A local controller can read the assignment from a server welcome. This command does not join a server.

1. Use the ID of the selected circuit, for example `indianapolis`. The ID must match the server track exactly.
2. Give the driver one binary welcome on standard input. Include the type byte 11. Remove the two bytes for the TCP length. Use at most 65,535 bytes. Close standard input after the message.
3. Check the exit code. On success, read one JSON object from standard output. Check the UDP port and the car model against your local selection. Discard the assignment when the connection ends.
4. Use `number` and `slot` for [practice or qualifying](#start-in-the-pits). Check that the local layout has this box. A box number gives no information about the location of the box.
5. Use `number` and `carId` in the local list for a [server race](#use-a-server-grid-and-clock). Use the race grid for the start position. Use `number`, `carId` and `connectionId` for [motion messages](#get-outgoing-motion-messages).

Example output for one synthetic car

```json
{"udpPort":9124,"connectionId":0,"carId":1001,"number":720,"slot":1,"model":35}
```

The reader selects the local car by its full ID. The standalone driver accepts race numbers from 1 to 999 and boxes from 1 to 24. The result excludes the server name, driver profiles and other cars. Keep the original welcome private.

In Rust, call `Assignment::read(message, track_id)`. Use `pit_entry()` for a pit session and `local_car()` for a race.

## Select a local layout by server ID

Use the standalone driver from the current source. This option runs offline. The controller must use the same track ID for the welcome check and the field.

1. Check each welcome with [`--assignment`](#read-a-pit-assignment). Keep the assigned number and slot together.
2. Find the file name in the table below. Put the files for that circuit in one local folder outside Git.
3. Start the field with the exact server ID and the folder. For example, use this command for the Red Bull Ring.

```powershell
.\driver.exe --field --server-track red_bull_ring ".\tracks" --timing default
```

4. Send the [pit command](#start-in-the-pits) with the assigned numbers and slots. Check the reply before you advance the cars.
5. For the race, use the [grid order](#use-a-server-grid-and-clock). Start a new process if the circuit changes.

For this example, supply `spielberg-raceline.csv`, `spielberg-positions.csv` and `spielberg-segments.json`. The driver requires a [height recording](local-outlines.md#add-height-from-a-recorded-drive). You can [measure the sectors in local practice](local-outlines.md#measure-sector-positions-on-windows). The sector file must give both `s1End` and `s2End`. If there are no sector positions, supply `--timing start_m first_m second_m` with three distances in metres. The option `--timing default` alone cannot supply missing sector positions.

Use one of these two sources for the pit lane.

- A [lane file](local-outlines.md#record-pit-boxes-and-height-on-windows), for example `spielberg.private.lane.json`.
- A [recorded drive and its markers](measured-pits.md), for example `spielberg-drive.csv` and `spielberg-markers.json`.

Keep the two sources in separate folders. Do not add a map or pit option to this command. The driver stops if the ID is unknown, a required file is missing or the two sources are mixed.

| Server ID | File name before the suffix |
| --- | --- |
| `barcelona` | `catalunya` |
| `cota` | `austin` |
| `hungaroring` | `budapest` |
| `nurburgring_24h` | `nordschleife` |
| `red_bull_ring` | `spielberg` |
| `brands_hatch`, `laguna_seca`, `mount_panorama`, `oulton_park`, `paul_ricard`, `watkins_glen` | Replace the underscore with a hyphen. |
| `donington`, `imola`, `indianapolis`, `kyalami`, `misano`, `monza`, `nurburgring`, `silverstone`, `snetterton`, `spa`, `suzuka`, `valencia`, `zandvoort`, `zolder` | Use the ID without changes. |

The name selects the files. It cannot confirm their origin or the order of the boxes. Check the positions, pit markers and timing lines in the game. The server supplies a box number only. The local file supplies its coordinates.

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

## Start before the green signal

Use `formationM` on `grid` or `race` to set the distance from the front row to the signal. Give the distance in metres along the centre line. Use a positive number less than one lap. Omit the field to start at the signal.

For example, use the same PowerShell window and driver as above. Each second has 400 steps.

```powershell
$frames = & {
    '{"op":"grid","epoch":1,"formationM":150,"releaseMs":3000,"greenMs":11765,"cars":[{"number":6,"slot":1},{"number":76,"slot":22},{"number":120,"slot":24}]}'
    1..11 | ForEach-Object { '{"op":"advance","epoch":1,"ticks":400}' }
    '{"op":"advance","epoch":1,"ticks":306}'
    '{"op":"advance","epoch":1,"ticks":1}'
} | & $driver --field | ForEach-Object { $_ | ConvertFrom-Json }

$frames[0,3,12,13] | Select-Object tick, phase, stampMs
$frames[12].cars | Format-Table slot, stationM, speedKmh, brake
```

The initial values of `stationM` are −150, −240 and −249 m. The `assign` and `regrid` commands keep the distance and clock before release. Each car starts from rest. The timing line stays 100 m after the signal on Mixed.

In this example the cars wait for 3 s. They drive in formation for 3,506 steps. At tick 4,706 the front row is at the signal. The first green step is tick 4,707. The drivers can then accelerate above 70 km/h.

Set `greenMs` for your circuit. The driver rejects a distance that requires more than 70 km/h on average. Allow extra time for acceleration and bends. Check the position of the front row at green. Traffic can delay the cars. The clock gives the signal even if the front row is early or late.

### Set the position of the short start

Add `--short-green 0.98` after `--field` to put the short start signal at 98% of the lap. Measure this fraction from the finish in the direction of travel. Use a value from zero up to, but not including, one. Zero selects the finish. The driver uses this option only for a grid with `formationM`. Without the option, both starts use the same signal.

The driver moves the short grid and its approach together. The full formation, timing lines, pit paths and coordinate origin stay in place. For example, on Mixed, `--short-green 0` puts the signal at station 100 m. With `formationM` set to 150, the front row starts at station −50 m. Other rows start 9 m apart. If a car crosses the finish before the clock gives green, its first timed lap starts at the next finish crossing. To allow for an early arrival, put the signal before the finish.

Use a measured position for each circuit. Check the grid, the direction of travel and the available road width. The option does not read a start zone from a server. The session clock still sets the time of green. A bend or traffic can delay a car. The driver allows up to 0.50 m of row position difference from 15 m before the short signal to 5 m after it. The 70 km/h speed limit stays in effect during formation.

## Read sector times during a lap

Add `--timing default` to keep the circuit lines and get a report at each crossing. On Mixed, these lines are at 100, 800 and 1415 metres. Without this option the reply has no `crossings` list.

To move the lines, give three distances in metres along the circuit from the green signal. Use this order.

1. Start and finish line. Use at least 10 m.
2. End of sector 1.
3. End of sector 2. Leave more than 100 m to the green signal.

Use increasing distances. Each line must cross the circuit once in the direction of travel. The lines must not touch. A car must not cross two lines in one step. The driver checks the lines before it reads a command.

For example, run the two-car example with `--field --timing 130 690 1570`. Read the reports in PowerShell.

```powershell
$frames | ForEach-Object { $_.crossings } |
    Format-Table number, slot, sector, timeMs, splitsMs, valid
```

For a local recording, put the file and the crossing distance first. For example, use `driver --field positions.csv 640 --pits pits.json --timing 130 690 1570`. Select distances and pit routes for that circuit. The 640 m value selects the lap in the recording. It does not set the start line.

For a map, use `driver --field --map track.json --timing default` or `driver --field --map track-raceline.csv --timing default`. Supply one [local outline](local-outlines.md). The driver selects the green signal on the circuit. The timing distances are relative to that signal. To add height to the racing line, put [a matching recording](local-outlines.md#add-height-from-a-recorded-drive) in `track-positions.csv`. The driver reads it automatically.

Read `crossings` in every successful reply. A batch can contain several crossings. The driver lists them by step and then by car order within a step. The list is empty if no car crossed a line. The driver ignores formation and pit travel. A car that joins the circuit beyond the start line must pass that line before its first timed lap.

| Field | Meaning |
| --- | --- |
| `number`, `slot` | Car number and assigned slot in this session |
| `sector` | 0 starts a lap. 1 and 2 end the first two sectors. 3 ends a lap and starts the next lap. There is no second report at that finish. |
| `timeMs`, `startMs` | Crossing time and lap start time in milliseconds from the start of the session. These values include the hold. |
| `stampMs` | Crossing time on the caller's 32-bit clock. Use `timeMs` for comparisons across a return to zero. |
| `splitsMs` | Three sector durations in milliseconds. A zero marks a sector that is not complete. |
| `valid`, `invalid` | Validity at this crossing and the first reason for an invalid lap. The clock uses `cut`, `pit` or `null`. The field can stop on a road error before it reports a crossing. |

## Collect race times in Rust

Use `Worker::timing()` to read accepted records and totals. The driver keeps these records in memory. It does not send them to a server.

- For `Worker::from_server`, supply green, flag and end in the same message. The collector starts when the driver accepts the message. The caller cannot change this window.
- For `Worker::new` or `Worker::with_formation`, call `collect_timing(flag_ms, end_ms)` before the first step. Use milliseconds from entry. The local collector can accept a lap that starts after the flag and finishes before `end_ms`. These limits do not stop the field.
- Read `frames()` after each successful advance. Each frame identifies the local entry and the sector. The first crossing of the start line has no sector. Each of the next two sectors gives a 14-byte record. The third sector gives a 29-byte record that includes the completed lap.
- Use `stats(entry)` for totals. Supply both the race number and the current slot. A replacement car starts with zero totals.
- A successful assignment or signal clears the last batch. A rejected command leaves it available.

The measurement count includes laps that the writer cannot accept. A server race with a finish window supplies only scored laps to this collector. The accepted count can include invalid laps. Compare eligible lap times to find the best lap.

### Read timing records from the standalone driver

Add `--timing-frames` to `driver --field`. For `grid` and `pits`, set both `flagMs` and `endMs`. For `pitclock`, the schedule supplies both times. For `race`, supply the flag and end times in the schedule that first gives green. Earlier schedules can omit green. If you omit the option, the replies have no `timingFrames` key.

For example, run a practice session on Mixed and show the records for one car.

```powershell
& {
    '{"op":"pits","epoch":1,"session":"practice","releaseMs":0,"flagMs":175000,"endMs":190000,"cars":[{"number":720,"slot":2}]}'
    1..190 | ForEach-Object { '{"op":"advance","epoch":1,"ticks":400}' }
} | & $driver --field --timing-frames | ForEach-Object {
    $reply = $_ | ConvertFrom-Json
    if (!$reply.ok) { throw $reply.error }
    $reply.timingFrames
}
```

Each successful reply contains a `timingFrames` array. Read each array once. An empty array means there are no new records. A rejected command gives an error without records. Each reply to `drive` covers only the steps in that reply.

- Use `number` and `slot` to identify the car. Keep each car's records in order.
- For `sector` 1 or 2, `bytes` contains one 14-byte sector record. For sector 3, it contains the 14-byte sector record and the 15-byte lap record. Each record already includes its length.
- The first crossing that starts a lap has no completed sector. Add `--timing default` to read the separate `crossings` array, including the start and the validity of each crossing.

The driver writes the records to standard output. It does not open a connection. A record does not confirm that a server accepted or saved a lap. Use an isolated test server. A server in the public lobby can report bot laps to public services.

## Run on Linux

Use a recent stable Rust toolchain on Linux x86-64. Run these commands from the repository root.

```sh
cargo build --manifest-path rust-bridge/Cargo.toml --no-default-features --locked --release --bin driver --target-dir target/field
target/field/release/driver --self-test
printf '%s\n' '{"op":"grid","epoch":1,"cars":[{"number":6,"slot":3}],"releaseMs":0,"greenMs":7000}' '{"op":"advance","epoch":1,"ticks":400}' | target/field/release/driver --field
```

The second reply shows tick 400 and phase `formation`. This check only runs the standalone driver.

## Start in the pits

For a source build, run these commands from the repository root in PowerShell 7. For the Windows download, open PowerShell 7 in the extracted folder. Replace the path in the first line with `.\engine\driver.exe`.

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

By default, the local pit lane is on the right of the circuit. Its 24 boxes are 8 m apart. The simulator uses the same default on Mixed and on a local recording. It uses the recording for road shape and slope only. A sharp turn near the boxes can prevent placement.

The car reports `stage` during practice and qualifying.

| Stage | Meaning |
| --- | --- |
| `pit` | The car waits in its box or drives along the lane. The default pit speed limit is 60 km/h. |
| `outLap` | The car has passed the speed limit line. It checks returning traffic and can slow down before the paths meet. |
| `timed` | After joining the circuit, the car has crossed the timing line in the forward direction. A valid lap can set a best time only if it meets the [session limits](#set-a-session-finish). |

The default exit route ends 135 m after the green signal on Mixed. It crosses the timing line at 100 m during the merge. This crossing cannot start a timed lap. The car must first return to the line on the circuit.

## Supply a pit layout

If you have measured box positions, use [a recorded exit or a list of lane points](measured-pits.md). These two options let the pit lane have its own height and direction. Select only one of `--pit-drive`, `--pit-lane` and `--pits`.

Use `--pits` to replace the default boxes in practice and qualifying. The [Mixed example](../rust-bridge/examples/mixed-pits.json) supplies three boxes on the left. Run this check in PowerShell.

```powershell
$driver = '.\target\field\release\driver.exe'
$layout = '.\rust-bridge\examples\mixed-pits.json'
$command = '{"op":"pits","session":"practice","epoch":1,"releaseMs":0,"cars":[{"number":76,"slot":24},{"number":6,"slot":2}]}'
$frame = $command | & $driver --field --pits $layout | ConvertFrom-Json
$frame.cars | Select-Object number, slot, stationM, stage
```

Car 76 starts at −89 m. Car 6 starts at −12.3 m. Both cars report `pit`. Use box 7 for a later arrival. A request for box 1 fails and leaves the session unchanged. The race grid still accepts positions 1 to 24.

For a recorded circuit, use `driver --field positions.csv 640 --pits pits.json`. Select the crossing for your recording. Supply a layout for that circuit. The origin is the green signal on the local circuit. With `--pits`, the simulator uses the circuit slope. This format has no separate pit heights or walls.

Use a UTF-8 JSON file without a byte order mark. The maximum file size is 8 MiB. Supply the four fields below. Use each field name once.

| Field | Required value |
| --- | --- |
| `limitEndM` | Station where the speed limit ends. Include clearance for the rear of the car. |
| `yieldM` | Station where the car must give way. Leave at least 30 m after the speed limit ends. |
| `joinM` | Station where the circuit driver takes control. Leave at least 50 m after the yield point. Use a station on the first lap. |
| `boxes` | List of 1 to 24 boxes. Give each box a unique integer `slot` from 1 to 24 and a list of `points`. |

To set a 50 km/h limit for all boxes, add `"speedLimitKmh": 50` at the same level as `limitEndM`. The car travels at approximately 49.7 km/h on a clear, level straight. For the default 60 km/h limit, omit `speedLimitKmh` or set it to `60`. The driver rejects other values.

1. Give 3 to 4096 pairs of `[station, offset]` for each box. Use metres for the pairs and for all three markers. Measure the station along the circuit from the green signal. A negative station is on the previous lap. A positive offset is to the left.
2. Start at the centre of the box. The first metre sets the heading. Give the car more than 18 m of travel before the speed limit ends.
3. Increase the station by at least 0.1 m per segment. Change the offset by at most 1 m per metre. Keep the path on one side and within 100 m of the centre line.
4. Stay at least 8 m from the centre line through the yield point. Use gradual turns. Put the last two points on the centre line, at least 10 m apart. End at `[joinM, 0]`.
5. Use one shared lane after the first 18 m of each route. At each common station, the offsets must agree. You can add points along a straight segment. Keep the lane clear of every other parking space. A driver can occupy an empty box later.

The driver checks all boxes before it reads the first command. It checks that the parked cars can leave in sequence. It then drives each path without traffic. A car must reach the circuit in 120 simulated seconds. A failed check stops startup. The trial runs add no session time or lap results.

Check the layout with traffic before you use it for a full session. The trial runs cannot predict every conflict between cars. Only a forward crossing after `joinM` can start a timed lap.

## Commands

Send one UTF-8 JSON object per line to standard input. Include the line ending in the limit of 8,192 bytes. Read one JSON reply per line from standard output. Each command gives one reply except `drive`, which can give several replies. Close the input after the last reply to stop the process. The simulation advances only when a command requests steps.

| Command | Required data | Effect |
| --- | --- | --- |
| `grid` | `epoch`, `cars`, `releaseMs`, `greenMs` | Start a new grid at tick zero. Clear all previous lap times. |
| [`race`](#use-a-server-grid-and-clock) | `epoch`, `startMs`, `local`, `grid`, `schedule` | Start at tick zero with a server grid and clock. |
| `regrid` | `epoch`, `grid` | Change the order of a server grid before release. |
| `signal` | `epoch`, `schedule` | Add times to the current server race. Keep the cars in place. |
| `pits` | `epoch`, `session`, `cars`, `releaseMs` | Start `practice` or `qualifying` at tick zero. Clear all previous lap times. |
| [`pitclock`](#use-a-server-clock-in-the-pits) | `epoch`, `index`, `startMs`, `cars`, `schedule` | Start practice or qualifying with the server clock. |
| `assign` | `epoch`, `cars` | Replace the complete list for `grid`, `pits` or `pitclock` before release. Keep the current clock. |
| `join` | `epoch`, `car` | Add one car in an available box during practice or qualifying. |
| `leave` | `epoch`, `number` | Remove one car during practice or qualifying. The clock can run with no cars. |
| `advance` | `epoch`, `ticks` | Run 1 to 400 steps of 2.5 ms each. Return the last state and all lap events in the batch. |
| [`drive`](#read-replies-in-real-time) | `epoch`, `ticks` | Run 1 to 24,000 steps. Send a reply every 12 steps and at the last step. |

- Use a positive integer for `epoch`. Increase it for each new session. Use the current value for all other commands.
- Start or replace a field with 1 to 24 cars. Read the results before removing a car. A new occupant of the same box starts at rest with no laps.
- Give each local car a different `number` from 1 to 999. Give each car a different `slot` from 1 to 24, or use the [complete order](#use-the-complete-order). The driver keeps the input order of the local cars.
- For `grid` and `pits`, give times as whole milliseconds from session entry. Use 0 to 3,600,000 for `releaseMs`. For a race, set `greenMs` at least 1,000 ms later and at most 3,600,000 ms from entry.
- Use the optional `startMs` on `grid` or `pits` to set the initial clock reading. Its range is 0 to 4,294,967,295. The default is zero. The clock returns to zero after 4,294,967,296 ms.
- To [start before the green signal](#start-before-the-green-signal), give `formationM` on `grid` or `race`.

## Use a server clock in the pits

Build the current source. Use `pitclock` once at entry to practice or qualifying. The controller supplies a complete schedule for the connection. The driver does not read subsequent changes to this schedule.

1. Get each car number and box from its [assignment](#read-a-pit-assignment).
2. Set `index` to the expected session index. Set `startMs` to the 32-bit client clock at entry. Use the same clock for the schedule and all cars in this field.
3. Supply the body of message 40 (0x28). Include the type byte. Omit the two length bytes. Wait for six valid times and an empty seventh marker. The driver reads the session type from byte 19 of the 23-byte tail. Type 0 selects practice. Type 4 selects qualifying.
4. At a session change, read the final results if available. Increase `epoch` and supply the new assignments and schedule. Use [`race`](#use-a-server-grid-and-clock) for a race. Discard old traffic samples.

Example for qualifying with two seconds left before release

```json
{"op":"pitclock","epoch":2,"index":1,"startMs":1000,"cars":[{"number":720,"slot":2}],"schedule":[40,1,1,0,0,0,0,1,0,128,59,69,1,0,128,59,69,1,0,128,59,69,1,0,78,109,72,1,0,244,123,72,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0]}
```

The first time starts the countdown. The next three times must give the same release. Allow at most one hour for the countdown. If release is in the past, the car can leave on the first step. The last two times give the flag and the end. Enter before the flag. If the two times are equal, the session ends at the flag.

The clock can return to zero. Keep each time less than half a clock cycle from entry. The interval from release to the end must not exceed 2,147,483,648 ms (half a cycle). Include the time before entry if the car joins after release.

## Use a server grid and clock

Use the standalone driver from the current source. The local controller supplies the data. The driver opens no network connection.

The server can send the grid before it sets the race times. Keep the grid for the next race. If the first race schedule has no times, wait for a schedule with the countdown start and release. Check the session index before you send `race`. Discard the grid if the circuit changes or the connection ends.

1. Set `startMs` to the client's 32-bit clock at entry. Use the same clock for all messages. Start before release or at release.
2. Give the server car ID and race number for each local car in `local`. Use each ID only once.
3. Supply each complete message as an array of bytes. Include the type byte. Omit the transport length.
4. Use `regrid` to change slots before release. Supply all rows again. Keep the same local cars.
5. Use `signal` when the server adds times. Send short batches of steps between signals. The driver finishes each batch before it reads the next command.

| Field | Message | Data |
| --- | --- | --- |
| `grid` | 63 (0x3f) | Row count and 1 to 24 rows of 8 bytes each. Each row starts with a 16-bit car ID. All rows count, including those of other cars. |
| `schedule` | 40 (0x28) | Session index, seven time markers and 23 bytes of session data. Byte 19 of these 23 bytes must be 10 for a race. |

Each marker is zero for an unknown time or one followed by a 32-bit floating point time in milliseconds. The messages use little-endian byte order.

Supply the countdown start and release first. The next times are the formation marker, green, flag and end. Leave the seventh marker empty. The driver accepts two, three, four or six consecutive times. You can supply all six in the first message. If you need a finish window, send both limits with green.

The flag must come after green. A server can set the end time equal to the flag time. In this case, the race ends at the flag without overtime. The manual `grid` and `pits` commands still require an end time after the flag.

The first release time stays fixed. Each update must keep the same session index and previous time intervals. The driver allows for rounding and a common clock shift. Each interval must agree with all earlier readings within their precision.

Allow at least one second from release to green. Give green within one hour of entry. Until then the cars stay in formation after release. If the driver knows the green time during a step, it compares the sector time with that time. A late green applies on the next step. The driver does not send a sector that ended before it received the green time. The driver rejects a new finish window if the flag time has passed.

Try this example on Mixed.

```jsonl
{"op":"race","epoch":1,"startMs":0,"formationM":150,"local":[{"carId":41,"number":6}],"grid":[63,2,5,0,0,0,0,0,0,0,41,0,0,0,0,0,0,0],"schedule":[40,7,1,0,0,0,0,1,0,0,122,68,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,10,0,0,0,0]}
{"op":"regrid","epoch":1,"grid":[63,2,41,0,0,0,0,0,0,0,5,0,0,0,0,0,0,0]}
{"op":"advance","epoch":1,"ticks":400}
{"op":"advance","epoch":1,"ticks":1}
{"op":"signal","epoch":1,"schedule":[40,7,1,0,0,0,0,1,0,0,122,68,1,0,128,59,69,1,0,148,24,70,1,0,140,185,71,1,0,156,224,71,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,10,0,0,0,0]}
```

Car 6 starts in slot 2. The second command moves it to slot 1 before release. At tick 400 the car is still on hold. At tick 401 it starts formation. The last command gives the green time of 9,765 ms. It leaves the clock at tick 401. The first green step is tick 3,907.

## Read replies in real time

To test `drive`, start `driver --field` on Mixed. Send each line after you read all replies to the previous command.

```jsonl
{"op":"grid","epoch":1,"releaseMs":0,"greenMs":7000,"cars":[{"number":6,"slot":3}]}
{"op":"drive","epoch":1,"ticks":25}
{"op":"advance","epoch":1,"ticks":1}
```

The grid reply gives tick 0. The three `drive` replies give ticks 12, 24 and 25. The first two have `driveEnd: false`. The last has `driveEnd: true`. The `advance` reply gives tick 26.

- Each `drive` starts a new timer. The driver schedules a reply every 30 ms. It sends a final reply after any remaining steps. The timer stops at the requested tick or at [session end](#set-a-session-finish), whichever comes first.
- For a one-minute test, request 24,000 ticks. Expect 2,000 replies if the session stays open. To change drivers during a pit session, use shorter commands. A `join` or `leave` command must wait for the last reply.
- Read each line promptly. A slow reader or a busy computer can delay the replies. The driver keeps all steps and reports. It can send several late replies in quick succession.
- Read the lap events and any requested sector or motion samples in **each** reply. Stop reading for this command when `driveEnd` is true or `ok` is false. The driver reads the next command only after this one ends.
- To [observe other cars](#observe-other-cars), use `advance`. The driver rejects a `traffic` field on `drive`. If the previous report included other cars, first send an `advance` with an empty traffic list at the current tick.

## Use the complete order

Use the order from your local controller for `grid`, `pits`, `pitclock` or `assign`. The first position is slot 1. Include the other cars in the order. Use `null` for each vacant position. For example, send this line to `driver --field`.

```jsonl
{"op":"grid","epoch":1,"releaseMs":3000,"greenMs":7000,"cars":{"order":[41,9,null,4],"local":[{"carId":4,"number":720},{"carId":41,"number":6}]}}
```

| Slot | Controller ID | Result |
| --- | --- | --- |
| 1 | 41 | Car 6 starts here. |
| 2 | 9 | Another controller operates this car. |
| 3 | — | The slot is empty. |
| 4 | 4 | Car 720 starts here. |

The reply lists car 720 first and car 6 second. It follows `local`. Timing reports use the race number and slot.

The other controller moves the car with ID 9. To supply [observations](#observe-other-cars) for that car, get its race number from the other controller. The ID alone does not give you the race number.

- Use 1 to 24 positions. Each ID must be a different integer from 0 to 65535. Zero is a valid ID.
- Include each local ID once in `order` and once in `local`. Omit `slot` from `local`. Give the complete new order for a correction before release.
- The order applies to one assignment. It does not reserve external pit boxes. For a later `join`, use the current box number from the controller in `car.slot`.

In Rust, call `assigned_entries(&order, &local)` with a slice of `Option<u16>` and a slice of `LocalCar`. Use `None` for a vacant position. Give the result to `Worker::new` or `Worker::assign`.

## Set a session finish

To set a time limit, add both `flagMs` and `endMs` to `grid` or `pits`. Give each time in whole milliseconds from session entry, up to 4,294,967,295. Do not use `null`. Set `flagMs` after `greenMs` in a race or after `releaseMs` in practice and qualifying. Set `endMs` after `flagMs`.

Use the `$driver` path from the two-car example on **Mixed**. Request one more second to see the driver stop during the last batch.

```powershell
$frames = & {
    '{"op":"grid","epoch":1,"cars":[{"number":720,"slot":24},{"number":6,"slot":3}],"releaseMs":3000,"greenMs":7000,"flagMs":45000,"endMs":95001}'
    1..96 | ForEach-Object { '{"op":"advance","epoch":1,"ticks":400}' }
} | & $driver --field | ForEach-Object { $_ | ConvertFrom-Json }

$frames[45,95,96] | Select-Object tick, phase, stampMs
$frames[-1].results | Format-Table number, slot, completed, bestMs, finishMs
```

At tick 18,000 the phase changes to `flag`. At tick 38,000 it is still `flag`. The last command advances one step to tick 38,001 (95,002.5 ms). The phase is now `ended`.

| First tick at or after | Phase | Effect |
| --- | --- | --- |
| `flagMs` | `flag` | The driver rejects `join` and `leave`. |
| `endMs` | `ended` | The driver stops the batch and rejects further `advance` and `drive` commands. |

The driver compares the crossing time in whole milliseconds with each limit. A lap must finish before `endMs` to count. An invalid lap counts towards the lap total but cannot set a best time. To start another session, send `grid`, `race`, `pits` or `pitclock` with a higher `epoch`.

Each car's `finishMs` stays `null` until it finishes. It then gives the finish time in milliseconds from session entry. The car continues to move. The driver stops timing that car and keeps its `completed` and `bestMs` values.

The `results` list stays empty until the phase is `ended`. Each row then gives `number`, `slot`, `completed`, `bestMs` and `finishMs` for one local car. The driver excludes observed cars and cars that left before the flag.

- In a **race**, the first local leader to complete a lap at or after `flagMs` wins. Each other car finishes when it next completes a lap, even if the winner has lapped it. Finishers come first, in order of decreasing lap count. For equal lap counts, the earlier finish comes first. The lower slot breaks a tie. Cars that did not finish follow in order of decreasing lap count, then increasing slot.
- In **practice and qualifying**, only laps that start before `flagMs` count. A car can complete its current lap after the flag. The driver lists the fastest valid lap first. Cars without a valid time have `bestMs` set to `null` and come last. For equal times or no time, the lower slot comes first.

Omit both limits to run without a time limit. The driver then omits `results` and `cars[].finishMs` from the replies.

## Read motion between commands

Use `--motion` to get samples between commands. Set the interval to a whole number of steps from 1 to 400. At 400 Hz, an interval of 12 steps gives one sample every 30 ms of simulation time. Each reply includes all samples from its batch of steps.

Use the driver path from the two-car example. In PowerShell, run this test on **Mixed**.

```powershell
$frames = & {
    '{"op":"grid","epoch":1,"cars":[{"number":720,"slot":3}],"releaseMs":0,"greenMs":7000}'
    '{"op":"advance","epoch":1,"ticks":20}'
    '{"op":"advance","epoch":1,"ticks":20}'
} | & $driver --field --motion 12 | ForEach-Object { $_ | ConvertFrom-Json }

$frames.motion | Select-Object tick, stampMs
$frames[-1].traffic | ConvertTo-Json -Depth 4
```

The first advance gives tick 12. The second gives ticks 24 and 36. The traffic report gives tick 40. The interval starts at tick zero in each new session. A change of slots keeps the clock.

- `motion` lists the samples in time order. Each sample gives `epoch`, `tick`, `stampMs` and the local `cars` in assignment order. A command that advances no steps returns an empty list. A sample can contain zero cars if all drivers left practice or qualifying.
- Each car has the same position, speed, wheel angles, engine speed and controls as the main reply at that tick. The sample also gives `yM`. This is the filtered height at the green signal plus `heightM`. With `--pit-drive` or `--pit-lane`, the model uses the measured pit height until the car joins the circuit. Otherwise, it uses the circuit profile. Read lap times and pit stages from the main reply.
- `traffic` gives the local car numbers, poses and velocities at the **last tick** of the reply. To exchange observations, use the same circuit, coordinate system and session clock in both controllers. Check the epoch and tick before each exchange. Copy the other controller's `traffic` object into your next `advance` command. Follow the [limits for observed cars](#observe-other-cars).

At interval 1, one reply can contain 9,600 car samples. Read a complete reply before you send the next command. For a smaller reply, increase the interval or request fewer steps. The 8,192-byte limit applies to commands only.

In Rust, call `Worker::sample_motion(12)` before the first advance. Use `Worker::motion()` after each successful advance. The samples remain available until the next successful advance, a new assignment, a successful `signal` or a change of interval. Use `Worker::snapshot()` for the current traffic report. It works without motion sampling.

## Get outgoing motion messages

Use a source build with `--motion`. Supply `updates` on an `advance` command. The driver returns one 68-byte message per local car at each sample. It does not open a connection. Use these messages for local tests.

```powershell
$replies = @(
    '{"op":"grid","epoch":1,"releaseMs":0,"greenMs":15000,"cars":[{"number":720,"slot":1}]}'
    '{"op":"advance","epoch":1,"ticks":36,"updates":[{"number":720,"connectionId":7,"carId":3,"sequence":254}]}'
) | & $driver --field --motion 12 | ForEach-Object { $_ | ConvertFrom-Json }
$replies[-1].updates | Select-Object tick, number, @{Name='Sequence'; Expression={$_.bytes[5]}}
```

The example uses synthetic IDs. Expect ticks 12, 24 and 36. Expect sequence bytes 254, 255 and 0.

1. Supply one object for each local car. Use the race `number`, the assigned `connectionId` and the assigned `carId`. The two IDs are unsigned 16-bit integers. Each connection and each car must occur only once. The slot is a separate value.
2. In a session started with `race`, keep the car IDs from the initial assignment. When you use [relay input](#read-server-motion-messages), exclude the observed IDs from `updates`.
3. Set `sequence` to the first byte for this car in this command. The byte increases by one per sample. After 255 it returns to zero. Count the actual messages for each car before you set the next value. A short command can return an empty list. The session can end before the requested step count.
4. Read `updates` in tick order. At each tick, the driver uses local assignment order. Each object contains `tick`, `number` and `bytes`. The timestamp uses the receiver clock of the local field. The driver discards fractional milliseconds.
5. Supply the list again for the next command. If you omit the list, the reply has no `updates` field. The `drive` command does not accept this list.

If the last local car leaves practice or qualifying, omit `updates` until a car joins. An empty list is invalid.

The message includes the type byte, both IDs, the sequence byte and the time. It includes the position, orientation, velocity, controls and lap position. The lap fraction starts at the **local finish line**. Check this reference separately for each server circuit. A local timing line can differ from the server line.

The driver estimates the pitch and vertical speed from the road slope. It uses the component of velocity along each wheel to estimate rotation. It includes the steering angle for both front wheels. The default calculation assumes free rolling. The circuit app can apply a [calibrated wheel response](vehicle-model.md#wheel-rotation-under-load) to each axle. The wheel and steering scales are estimates from local observations. The model has no body roll or suspension movement. A successful read of the message does not confirm the display in the game.

### Report the location of each car

Use `driver --field --motion 12 --location-frames`. Supply the [motion update](#get-outgoing-motion-messages) destinations in `updates` on each `advance` command. Read `locationFrames` even when a short command produces no motion sample. Without destinations, the driver omits this array.

The array contains the first location for each assignment and then only changes. It contains one object for each change. Use `number` and `slot` to select the car. The six bytes in `bytes` include the length and the assigned car ID. Keep the location record separate from the motion reports.

- A car in the `pit` stage has location 2. At the end of the local speed limit, the stage changes to `outLap` and the location changes to 1. This boundary depends on the pit layout. It does not identify the physical end of every pit lane.
- A car on the grid or on a timed lap has location 1.
- The driver checks the location at the end of each successful `advance` with destinations. A rejected command does not change the last reported location.
- A new epoch, a new occupant, a different slot or a change of connection or car ID causes a new report. A car that leaves and joins again also gets a new report.

Use a short interval between requests. The server can close practice or qualifying when the timer expires if it has no car on the track. Check the server state before you process more laps.

## Observe other cars

A local controller can send the motion of up to 24 other cars with each `advance` command. These cars have no slot in this driver. Only the local cars get controls, contact forces and lap results.

Run `driver --field` on Mixed. Send one line at a time.

```jsonl
{"op":"grid","epoch":1,"cars":[{"number":720,"slot":1}],"releaseMs":0,"greenMs":15000}
{"op":"advance","epoch":1,"ticks":40,"traffic":{"tick":0,"cars":[{"number":987,"xM":144.494973,"zM":-226.379542,"yawRad":0.37,"vxMps":0,"vzMps":0}]}}
{"op":"advance","epoch":1,"ticks":400,"traffic":{"tick":40,"cars":[]}}
```

Car 987 is stationary, 5.5 m ahead of car 720. At tick 40, car 720 must be at rest with the brake on. The third command clears the lane. At tick 440, car 720 must be moving. Each reply contains only car 720.

1. Use the current `epoch` and the `tick` from the last reply. Supply all observed cars at this tick. Two controllers must exchange samples before either advances.
2. Set a different `number` from 1 to 999 for each observed car. Do not use a local car number. Use the fields in the table below. Omit all other fields from the car object.
3. Request 1 to 40 ticks with a nonempty list. Each tick takes 2.5 ms of simulated time. The driver uses the initial sample on the first step. For the remaining steps, it projects the position at constant world velocity. It uses the reported turn rate for the heading, with one exception during formation.
4. Send a new list with each subsequent `advance`. To clear traffic, send `cars: []` inside `traffic` at the current tick. An empty list permits up to 400 ticks. You can then omit `traffic`. A new session also clears the requirement.

| Field | Unit and limits |
| --- | --- |
| `xM`, `zM` | Centre position on the same circuit in metres. Each coordinate is between −1,000,000 and 1,000,000. |
| `vxMps`, `vzMps` | Velocity along the same world axes in m/s. Maximum combined speed is 150 m/s. |
| `yawRad` | Heading in radians from positive X towards positive Z. The absolute value can be up to 1,000,000 radians to allow for completed laps. |
| `yawRateRps` | Optional angular velocity in radians per second from −20 to 20. The default is zero. |

The driver checks for traffic before pit release, at the exit, in formation and on the circuit. It can slow down or wait for room before a lane change. It models each observed car as a rectangle 4.8 m long and 2 m wide. It cannot apply a contact impulse to another controller. A sudden turn or late report can still cause an overlap.

Keep the same number for each car in successive lists. You can change the order of the list. After the green signal in a race, one local driver at a time can pass a slower observed car on a long straight or a gentle bend. The driver checks the road and the gap to cars in front and behind. A blocked lane can delay the pass. The driver does not start a pass around a stationary car.

The driver waits if it detects an oncoming car or a car below 10 m/s ahead in the passing lane. This can delay a pass even when the other car is far away. If the leader leaves during a lane change, the driver completes the change. It checks the road and all remaining cars before it returns. Only local cars get lap times. Practice and qualifying use the observations to control speed and pit release.

### Check a blocked pit exit

If a car stops across the merge, the driver can wait before the yield point. The check uses the path from the yield point to the handover and includes a 6 m stopping gap beyond the handover. It uses the heading and size of the other car. It treats a reported speed of 0.1 m/s or less as a stop for this check.

Send the observation before the driver needs to brake. Continue to report the car while it blocks the exit. The driver checks the path again at each step. When the path is clear, the driver can continue if other traffic permits. A late observation can still put the car on the racing line.

### Read server motion messages

Build the current source. A local controller can supply server motion messages to `advance`. Use `relay` in place of `traffic`. The driver does not connect to a server.

1. Set `relay.tick` to the tick in the last reply. Use the same circuit, world axes and receiver clock.
2. Set `relay.observed` to a list of 1 to 24 objects. Give each car a unique `carId` and a unique race `number`. Keep the same number for the same car. Exclude local cars. Only a session started with `race` keeps the local server IDs for this check. All sessions check the local race numbers.
3. Put one or more byte arrays in `relay.packets`. Include the message type. Use type 30 with one 63-byte report. For type 57, include the count byte and 1 to 8 reports. Supply exactly one report per listed ID. Select the latest reports before you send the command. The formation driver keeps one source observation for each car in the current list.
4. Check the time of each report. The server adjusts each time to the receiver clock. The age of a report plus the duration of the command must not exceed 100 ms. For example, a report that is 25 ms old permits 30 steps. A future time is invalid.
5. To remove all observations, use `traffic` with the current tick and an empty `cars` list. If a command fails validation, correct it and try again at the same tick.

The driver uses the X and Z positions and velocities. It projects each position to the start of the command at constant velocity. It adds a quarter turn to the reported heading. The initial turn rate of the vehicle body stays at zero. The [formation checks](#formation-with-more-than-one-controller) still apply.

After green in a race, the Native Engine also uses the Y position and vertical speed for contact. This check requires a circuit height profile and server motion reports. It applies to the relay input and private sessions. The direct `traffic` input has no height or source clock. It continues to supply observations for driving decisions only.

- The driver must receive two reports with different times for the same server ID and race number. The interval must not exceed 100 ms. A missing car loses its contact history.
- The driver compares the projected positions at the end of each physics step. It ignores a height difference of more than 3 m and an overlap of more than 0.75 m. These limits reject separate road levels and large position changes. They can also exclude an impact after a late report.
- The calculation uses a copy of the other car with the mass and rotational inertia of the local car. Only the local car gets a correction. A repeated report can correct the separation. It cannot apply a second impulse to the same pair.

- The driver uses the same contact order if the order of the reports changes. The maximum change in position includes the movement in the step and all corrections. The limit is 119.9 m/s for this step. It keeps the result below the 120 m/s limit of the clock. Some overlap can remain until the next step.

The two controllers do not share one physics calculation. An impact can move the car off the road or into a local car. The affected cars continue to drive. They stop a lane change and use the assigned lane again. If the car is more than 1 m from its route, the speed target is at most 12 m/s during recovery. The clock uses the position of all four wheels. A cut or contact with the pit lane makes the lap invalid.

Recovery ends after one second without contact on the road within 0.5 m of the lane and within about 8 degrees of its direction. The usual stop conditions still apply to cars outside the contact group. An impact during the formation does not start recovery.

During formation, the driver can open a gap to the car behind before a close outside pass. The private session and the relay input use the same check.

- Match the car ID and race number in two successive reports. Use the original positions and times. A repeated or earlier time cannot give a new turn estimate.
- Use an interval of 1 to 100 ms. The most recent position must be at most 70 ms old. Check the change in heading against the position and velocity of the car.
- To open the rear gap, use the estimate only on the first step. Allow for the distance that the car has already moved towards the lane since the measurement. Keep the speed and brake limits.
- If the outside car turns away, keep the gap only while its heading and velocity both point away from the local car. Check the same pair at each step. If a different server ID gets either race number, cancel the old gap. This check also applies after a missing report.

A car can start to turn back to a parallel heading during transmission. If the report is at most 70 ms old, the driver checks whether the car entered the lane before the report arrived. A small overlap can also start after the report arrives. If the local driver then brakes for an outside car, the car behind can hit the local car.

For a close outside pass, the driver also checks for entry during the pass. The outside car must be more than 6 m behind and more than 2 m/s faster than the formation speed limit. The driver must be able to open a 9 m gap before the outside car draws level. Otherwise, keep the usual check for a later gap. To estimate the time until the outside car is 6 m ahead, the driver uses the difference between its speed and the forward speed of the car in the same row. The driver uses the measured side clearance and the estimated turn rate. The calculation stops at the first parallel heading or at the end of the pass, whichever occurs first. It can open the rear gap earlier. It does not change the reported position, the brake limits or the contact check.

A bend can enter the 62 m preview during transmission. If the usual checks do not confirm the straight, the driver can check 62 m ahead of and behind its estimated position at the time of measurement. The driver uses its current speed along the lane, up to the formation speed limit, to estimate that position. For this check, the outside car must still be more than 6 m behind. The straight must extend past its nose until 0.2 s after it can get 6 m ahead at the formation speed limit.

If the pass needs more straight road than is available at the formation speed limit, the driver can set a lower speed limit for this pair of cars. The turn estimate must indicate entry into the lane. The other car in the row must be at least 6 m behind. The outside car must be more than 6 m behind.

- First calculate the constant speed that gives a 9 m lead over the other car in the row when the outside car draws level.
- If this speed does not meet the limits below, check the speed difference between the two observed cars. The outside car must gain at least 12 m in one second on the other car in the row. Only then try a second target. Calculate the speed that gives the same 9 m lead when the outside car is 6 m ahead of the local car.
- For each target, use at least the current speed and at least 16.2 m/s. Add 0.3 m/s for the road check. The result must be below the formation speed limit. At this speed, the road must stay straight until 0.4 s after the outside car can get 6 m ahead. Include its front bumper.
- Keep the lower limit with the rear gap for the same pair. A lower traffic limit or a brake command still applies. The estimated lead assumes constant speeds. It does not guarantee the actual distance between cars.

On a straight, the driver can also use the estimate to apply the brakes before the two cars in a row come level. The other car must be slightly ahead. Its heading, velocity and turn must all point towards the local lane. At the current speeds, the centres must come level in less than 0.1 s.

- Use a report that was 2.5 to 70 ms old on arrival. Multiply the turn rate by this age to estimate the change in direction before arrival.
- Check if the other car can reach the lane margin in less than 2 s with this correction. Apply the usual low speed limit for a crossing car. Keep the original position, heading and velocity for all other checks.
- Keep the same angle between reports. Discard it at the next measurement, when the report is missing or when the total age reaches 100 ms.

On a straight, a faster car can pass on the outside while the other car in the row moves behind the local car. Braking for the outside car can cause contact with the car behind. The relay can give the heading and velocity of the outside car with a body turn rate of zero.

For a zero turn rate, the driver can use a straight path for the outside car. If the other car in the row closes the gap, the driver allows 0.1 s at the current closing speed. It must then have space to match the speed of that car at 6 m/s² and keep more than 0.30 m between the cars along the road. The heading and velocity of the outside car must both point away from the local lane. The side clearance must exceed 0.10 m. The driver includes the angle of the outside car in this check.

At the formation speed limit, the outside car must move more than 6 m ahead in one second. The road must stay straight up to the nose of that car when the gap reaches 6 m. The driver checks the conditions again at each step. Other speed limits still apply.

An outside car can also pass on a parallel path with 0.10 m or less between the sides. For this case, the driver can use a speed limit of 16.5 m/s instead of 5.5 m/s. The same check for the car behind applies. All other speed limits still apply.

- The tail of the outside car must be ahead of the centre of the local car. The outside car must travel at least 10 m/s faster than the formation speed limit. Its heading and velocity must be parallel to the road. Its reported turn rate must be zero.
- The road must stay straight to the nose of the outside car when it gets 6 m ahead. Use the formation speed limit for the local car in this calculation.
- Allow space for the tail if the outside car starts to turn away. Use the circuit corner acceleration of 12 m/s². Multiply this acceleration by the square of the distance from the car centre to a corner. Divide by twice the square of the speed of the outside car. At 30 m/s, a car with a corner distance of 2.6 m needs more than 45 mm. This estimate does not cover a sudden turn towards the local lane.

If the car behind travels parallel to the local car, the sides can overlap across the road. The two cars still have space between them along the road. A small change in the reported heading of the outside car can put its tail just inside the 0.10 m limit. A brake input at this point can cause contact with the car behind.

For this condition, the driver can use a speed limit between 5.5 and 16.5 m/s. The previous checks for the rear gap and the straight road still apply.

- The outside car must have a reported turn rate of zero. Its velocity must agree with its heading. Allow a lateral speed of up to 0.00001 m/s relative to the car body for rounding.
- The outside car can move away from the local lane. Its heading and velocity must both point away. For parallel motion, the lower formation limit must already apply to the pair.
- From the side clearance, subtract the estimated tail movement and the lateral overlap with the parallel car behind. The remaining space must be positive.
- Divide the remaining space by 0.10 m minus the estimated tail movement. Use this fraction to interpolate between the squares of the two speeds. Take the square root for the speed limit. This gives a linear change in stopping distance at constant deceleration.
- If the limit is more than 1.2 m/s below the speed of the car behind, keep the usual brake request. At 6 m/s², the driver can close this speed difference in 0.2 s. A lower limit from other traffic still applies.

When the rear gap is active, the driver can move the steering target by up to 0.06 m to give the outside car more space. The tail of that car can move inwards when it turns away. Both cars must still be in the report. A different server ID cannot continue the steering correction for the same race number.

- For the additional correction, the partner must stay more than 6 m behind for the next 0.5 s at the current relative speed.
- On a straight, the driver can keep an active offset for the same pair before the partner falls 6 m behind. The partner must be behind the rear bumper and on the inside. Each corner circle includes all possible headings of one car. Subtract 0.06 m from each axis of the separation. Subtract another 0.03 m from the lead for a speed loss of 0.3 m/s during 0.1 s. The gap between the circles must exceed 0.30 m. The distance must increase even at the lower local speed. This check cannot start a correction or change a brake input.
- Usually the outside car must be more than 6 m behind at the start. After 0.1 s at the current relative speed, the calculated distance between the bumpers must be more than 0.12 m.
- If a report omits a car, stop the additional check for the pair. The usual steering checks still apply to the visible car. When both cars are visible, check the two race numbers and the two server IDs again.
- If there is too little space between the bumpers for the usual check, the driver can use the current side clearance. The outside car must be more than 6 m behind. Only a plan for an early lane entry can use this check at 6 m or less. The nose of the outside car must stay behind the centre of the local car for 0.1 s. The outside car must gain less than 10 m/s on a car at formation speed. The current side clearance must be sufficient for the rear of the outside car to turn towards the local car.
- The driver checks for 2 s of straight road before the first input. To continue the correction for the same pair, it checks for 1.5 s of straight road. The speed limits and brake checks still apply.

With two cars in a relay report, the driver can also make space before the outside car draws level. The inside car must move towards the lane from behind. It must not gain on the local car. To start this steering correction, the driver needs a new report with a zero turn rate for the inside car.

- Use the current speeds along the road. When the outside car is 6 m behind the local car, the inside car must be more than 6 m behind the local car.
- Repeat the calculation at formation speed. If the inside car will be at least 9 m behind when the outside car draws level, use the usual steering checks. There is one exception for a slower pass. The inside car must travel at less than 16.5 m/s. The outside car must gain less than 10 m/s on a car at formation speed. Check the clearance before the usual brake input. If the inside car falls behind by more than 5 m/s, also see the separate check for a fast crossing below.
- Check the side gap for up to 0.5 s. Stop this check when the distance along the road exceeds the sum of the two corner radii plus 0.30 m. Each radius is the distance from the centre of a car to its farthest corner.
- Allow for the angle of both cars and the turn rate of the inside car. Keep more than 0.30 m between the sides at parallel headings and more than 0.12 m between the projected corners.

If the outside car turns away after an early lane entry, the driver can keep the extra distance to the car behind. With no measured turn rate, the heading and velocity must both point away from the lane. The server IDs must still identify the same pair.

For a slower outside pass, the driver can also make a short correction near the end of the pass. Both race numbers and both server IDs must agree with the previous step. The outside car must first move parallel to the road. The road must stay straight to the front corner of the outside car when the gap reaches 6 m at a local speed of 16.5 m/s. Use the heading of each car to calculate the distance from its centre to its farthest corner along the road. Its speed must exceed the formation limit by more than 2 m/s and less than 10 m/s.

- The outside car must have less than 0.05 m of side clearance from the local car at the lane centre. Its tail must be past the centre of the local car. At the current speeds, the gap between the centres must reach 6 m within 0.2 s.
- The other car in the row must approach from behind. At the start of the correction, allow 0.1 s and space to match its speed at 6 m/s². At the start of the correction, the estimated overlap across the road at the end of the pass must not exceed 0.05 m.
- If one more brake step at 20 m/s² can use the available space, check the delay of the last report. Use the estimated turn only if the other car moves in the direction of its heading and turns towards a parallel heading. Use only the angle during the delay, up to 70 ms. Stop at the parallel heading. Keep the original speed along the road for the rear clearance check.
- After the correction starts, a larger estimate of side overlap alone does not cancel it. A sudden brake input can cause contact with the car behind. On each step, check that the distance between the bumpers at the end of the pass still exceeds 0.30 m at the current speeds.
- Move the steering target 0.08 m away from the outside car. If the estimated tail movement exceeds the side clearance at the lane centre, add the difference to the offset. Apply the limits below. Stop the correction when the outside tail clears the local car.
- First, limit the extra offset to 0.02 m. For a side clearance below 0.02 m, divide the clearance by 0.02 m to get `t`. Use `0.02 × t² × (3 − 2 × t)` metres as the limit. At 5 mm of clearance, this permits an extra 3.125 mm.
- While the local car coasts, increase only the extra offset. The nose needs time to move away from the outside tail. Use the distance to the midpoint between the local centre and the nose. Let `c` decrease from 1 to 0 as the outside tail moves from the centre to this midpoint.
- For 10 to 20 mm of clearance, multiply the extra offset by `1 + 6c + 100c(1 − c)`. The factor starts at 7. The last term adds up to 25 and is zero at both ends. The steering target stays less than 0.662 m from the lane centre. This limit applies to the target. It does not specify how far the car moves. Keep the factor at 1 after the midpoint.
- From 20 to 40 mm of clearance, decrease only the last term linearly to zero. This limits the movement of the rear corner towards the other car in the row. At 40 mm or more, use `1 + 6c`.
- At 5 mm of clearance or less, always use a factor of 1 to limit the movement of the local tail. Between 5 and 10 mm, increase the factor linearly with clearance.
- Hold the speed limit at the current speed until the tail passes the midpoint between the centre and the nose. Then use a limit of 16.5 m/s. Other limits still apply.
- The outside car can turn away during the correction. Its heading and velocity must both point away. A missing car or a change of identity cancels the correction.

An empty list clears the history. A new grid also clears it. These checks do not change the reported vehicle heading or the contact geometry.

This example puts a stationary car at the world origin. It uses a synthetic report with ID 260 and time zero.

```powershell
$packet = [byte[]]::new(64)
$packet[0] = 30
$packet[1] = 4
$packet[2] = 1
$relay = @{
    tick = 0
    observed = @(@{ carId = 260; number = 987 })
    packets = @(,$packet)
}
@(
    '{"op":"grid","epoch":1,"releaseMs":0,"greenMs":15000,"cars":[{"number":720,"slot":1}]}'
    @{ op = 'advance'; epoch = 1; ticks = 40; relay = $relay } | ConvertTo-Json -Depth 6 -Compress
) | & $driver --field
```

### Formation with more than one controller

Give all controllers the same circuit, formation distance, release time and green time. Assign each slot to only one driver. Send the other cars' positions from the start of the formation. During the first 9 m, the driver uses the position and heading of each numbered car to identify its grid slot. For best results, start each car at the position that the grid reply gives it.

Send the measured turn rate in `yawRateRps` when it is available. If the rate is zero or absent, the driver can estimate it from two successive reports for the same car. This applies only when the cars are side by side in a bend. The car on the inside must turn away from the local car. The change in heading must agree with the positions and velocities.

For a nonzero rate, the driver checks consecutive reports through at least 0.15 rad of the turn. Each pair of rates must have the same direction as the turn. Both rates must be less than half the rate calculated from the change in heading. The driver keeps the reported rate if the inside car points towards the local lane. It also keeps that rate if the inside car turns more slowly than the local car by more than 0.02 rad/s.

If the turn rate is missing between two low readings, continue to send the other measurements. The next low reading must arrive within 10 ms of the first missing rate. The driver checks the direction and speed of the turn during the gap. If the direction changes or the calculated rates differ by more than 0.05 rad/s or 25% of the lowest rate, the driver starts the check again.

The first step uses the measured position, velocity, heading and turn rate. For a command of one step, the driver can use a confirmed turn to predict the path of the other car in its row. This prediction can change the speed limit for the group. The driver beside the other car still applies the brake limit from the measurements.

For a longer command, the driver can use the estimated rate to calculate the heading after the first step. The estimate expires at the next report or at green, whichever comes first. At green, the driver calculates the heading from the original report and the elapsed time. An empty list clears the previous report.

On a straight, the driver can move its steering target up to 0.74 m away from the other car in its row. It checks the lane for bends up to 62 m ahead and 62 m behind. It also checks for local and observed cars on the outside. A car alongside or a car that approaches from behind can prevent the move. The driver allows two seconds to move out and return. It checks if the car behind can reach it during this time, even if the driver must stop.

The driver estimates the distance between the cars along the road when their sides can first touch. It uses the angle of the other car to check if its nose can reach the rear of the local car. A bend or a third car can force an early return to the lane. For a close pass behind, the driver can keep the usual controls to prevent this return.

If the only observed car is the other car in the row, the driver can also check its heading 0.5 s ahead. If its nose can turn into the path of the local car, the driver can steer away early. The road must stay straight through the point of possible contact.

For the usual steering correction, the local car must be level with the other car or ahead of it. The space between the sides at the lane centre must exceed 0.7 m. If the brake is on at this check, the local car must also gain more than 2.5 m for each metre that the other car moves towards it.

The steering target can move later. A brake input after the check does not cancel permission by itself. The driver checks the outside space at each step. If a car blocks the move, the driver checks the start conditions again.

A close pass on the outside has an extra check. The driver records the race number of the nearest car that blocks the move as it passes. The same car must move at least 6 m ahead. Beyond 6 m, the driver allows less than 100 ms of travel at the relative speed.

The driver can then release the crossing brake and steer away from the other car in its row. Both cars in the row must travel below 16.5 m/s when this starts. The local car must be ahead or level and must increase its lead. The driver allows 0.5 s to steer. It includes the angle of the other car's nose and 0.30 m of extra space in this check. The outside must stay clear. If the passing car leaves the report after the driver starts to steer, the driver can finish the move. The other car in the row must still be in the report.

With a row behind, a second brake input can put the local car in the path of a car that passes on the outside. The driver compares the time to restore the usual 6 m gap with the time until the outside car draws level. For a close pass 1 to 2 s after the correction starts, the driver can temporarily request a 9 m gap. The speed limits still apply.

If the other car in the row starts to turn back towards a parallel heading, the driver can check whether the lead will reach 6 m before lane entry. This check requires a new report with a turn estimate no more than 70 ms old. The brake must be off.

The driver uses the full speed of the other car and its own current forward speed. The lead must reach 6 m within 0.3 s. At the reported turn rate, the other car must still have side clearance at that time. The driver does not calculate the turn beyond a parallel heading. The outside car must stay more than 6 m behind until the lead reaches 6 m and for at least 0.2 s. At the formation speed limit, the lead must reach 9 m by the time the outside car draws level. If it cannot, the driver can still use the later check below. The checks for lane entry and available straight road still apply.

The other car in the row can enter the lane before the outside car draws level. The driver can have less than 9 m of lead at lane entry, even if the calculated lead is 9 m or more when the outside car draws level. For this case, check the lead at the usual brake input before you use the later speed check for a slower pass.

1. Subtract the forward speed of the other car from the formation speed limit. Subtract a further 0.3 m/s to allow for coasting. Use zero if the result is negative.
2. Multiply the result by the response time of 0.2 s. Subtract this distance from 6 m to get the lead at the brake input.
3. This lead must exceed half the sum of the two car lengths plus 0.30 m.
4. If this check fails, repeat steps 1 to 3 with a local speed 0.3 m/s below the formation speed limit. Keep the subtraction in step 1. If this second check passes, the **current** lead must also exceed the distance in step 3. All other speed and braking checks still apply.

The driver can prepare for the second check or for a fast crossing on a straight. It can use the full steering offset of 0.06 m. This steering input does not give permission to release the brake.

- Both cars must be visible. To start, use a new report with no indication of a turn by the other car in the row. At current speeds, the lead after 0.1 s must still be less than half the sum of the two car lengths. This time limit does not apply to an active correction for the same outside car.
- The outside car must gain more than 2 m/s on the local car. At the formation speed limit, the gain must be more than 2 m/s and less than 10 m/s.
- Decrease the current local speed by 0.3 m/s for the calculation. When the outside car gets to 6 m behind, the other car in the row must be more than 6 m behind. Keep the usual clearance between the corners of the cars.

**If the stop gap opens during the pass.** On a straight, the driver can also prepare the 0.06 m offset under the conditions below. This alternative does not apply during a fast crossing behind the local car. The usual checks for the corners, the reports and the clearance before braking still apply.

- The local speed must be no more than 0.3 m/s below the formation limit. The outside car must gain at least 6 m/s and less than 10 m/s on a car at the limit.
- Keep the full corner radius for the inside car. For the local car, calculate the distance from its centre to its farthest corner along the road. Add 0.06 m and the estimated travel of the corner at the current turn rate. Use at least 0.5 s for this estimate. Increase the time if necessary to get the sum of both full radii plus 0.33 m of lead. Limit the result for the local car to its full corner radius.
- Add the two distances and 0.30 m to get the required lead for the side check. Before the first input, allow an extra 0.06 m for steering and 0.03 m for a speed loss of 0.3 m/s during 0.1 s. Check the side gap until the lead reaches this value. Keep more than 0.30 m between the sides at parallel headings. The lead after 0.1 s must still be less than half the sum of the car lengths. These two initial checks do not apply if the correction continues or the actual offset already gives the outside tail sufficient space.
- If the outside clearance at the lane centre is less than 0.03 m, the driver can use the diagonal distance to the rear corner. The inside car must move towards the lane and fall behind. The current side clearance at the lane centre must exceed 0.30 m.
  1. Add 0.30 m to the full corner radius of the inside car. Use this distance as the radius of a circle around that car.
  2. Allow for 0.06 m of steering and the estimated corner movement on both axes of the local car. Include the first steering input in the time estimate.
  3. Before a new input, the driver can use a smaller estimate of corner movement along the road. This check applies if the outside tail needs more space and the side gap increases. The current side gap must be greater than zero. Allow for a decrease in local speed of 0.3 m/s. The outside car must stay more than 6 m behind for 0.1 s. At the current lateral speeds, there must be space for the tail after 0.1 s. The side gap must reach 0.06 m within 0.5 s and no later than the time when the outside car gets to 6 m behind.
  4. If these checks pass, multiply the current transverse extent of the local car from its centre by the estimated rotation in radians. Use this distance for movement along the road only. Keep the full corner radius for sideways movement. Keep both steering allowances and all brake checks.
  5. Calculate the minimum lead that keeps the rear corner outside the circle when the side clearance at the lane centre decreases to 0.30 m. Use this lead only if the distance to the corner increases at the current relative velocity. Otherwise, keep the original lead requirement.
- Subtract 0.3 m/s from the lower of the local speed and the formation limit. At this speed the local car must gain on the inside car. Check the lead at three positions of the outside car. Use the current lead for a position that the outside car has passed.

| Position of the outside car | Required lead over the inside car |
|---|---|
| 6 m behind | More than half the sum of the car lengths plus 0.30 m |
| Level | More than 6 m |
| 6 m ahead | More than 9 m |

If the inside car stops its move, do not immediately steer back towards the outside car. Keep the 0.06 m offset only for an active pair correction with the same outside car. Both reports must be available. The inside car must be behind the local car with no overlap along the road. For the next 0.5 s, calculate the side clearance with the local car at the lane centre. Allow for rotation of the inside car. At this reference position, require more than 0.30 m between parallel sides and more than 0.12 m between the projected corners. A steering offset towards the inside car decreases the actual clearance. Keep the original time of the pair correction.

If the inside report stops during this correction, the driver can keep its speed for up to 0.1 s after the last check of both cars. This request changes only the instruction to wait for the rear row. The same outside car must continue on a parallel path more than 6 m behind. Its side clearance must be less than 0.30 m. Check the speed range again on each step. Do not cancel a brake input. A report from the outside car alone cannot extend the time limit.

**If the tail clears between reports.** The driver can start the speed plan for an early lane entry before the rear clearance reaches 0.30 m. It must have positive rear clearance and sufficient space for the outside tail. Both cars must be visible. There must be no brake input or crossing brake request.

- Require the active steering correction for the outside car. Alternatively, require at least 0.06 m of actual side clearance from that car and a new measurement or an active plan for the same pair.
- At the lower calculation speed, require more than 0.30 m of rear clearance within 0.1 s and before the outside car reaches 6 m behind. The inside car must enter the lane before the outside car draws level. Require a lead of more than 6 m at entry and at least 9 m when the outside car is 6 m ahead.
- Check the same two cars again as the inside car starts to straighten. If the relay indicates a turn, use the full speed of the inside car for the lead checks.
- A new report can show a turn towards a parallel heading. To start with this report, require at least 0.06 m of actual side clearance from the outside car. Before full rear clearance, also require at least 0.06 m after 0.1 s at the current lateral closing speed. Check the travel across the road at the reported turn rate. Include the report delay, up to 70 ms. Require entry before the outside car draws level. Stop the calculation at a parallel heading.

**Fast crossing behind the local car.** If the inside car falls behind by more than 5 m/s, the local driver can reach full braking before the next report. A steering correction for a bend has priority. On a straight, the driver can still prepare the gap as specified above. The outside car alone cannot cause this correction.

The driver can also start the slower pass check before the rear clearance reaches 0.30 m. This is a separate alternative to step 4. The following conditions apply.

- The local car must have positive rear clearance. Its forward speed must be no more than 0.3 m/s below the formation speed limit. There must be no brake input and no brake request for a crossing.
- Both relay IDs must be available. Use a new measurement or the straight projection for the same correction as specified below. Check the side clearance for the rear of the outside car.
- The outside car must be more than 6 m behind. Its gain on a car at formation speed must be at least 6 m/s and less than 10 m/s.
- Subtract 0.3 m/s from the lower of the local speed along the road and the formation speed limit. At this speed, require more than 6 m of lead when the outside car is 6 m behind. Require at least 9 m of lead when it is 6 m ahead.
- Keep the checks for lane entry and available road. Do not continue this coast request if a report omits a car.

The side clearance can still be too small while the driver steers away from the outside car. The driver can limit the change in the row speed request to its current speed for one step. It must check again on the next step. The current side clearance must be positive and increasing. At the current lateral speed it must be sufficient for the outside tail within 0.1 s. The outside car must stay more than 6 m behind for 0.4 s. Allow for a loss of 0.3 m/s in local speed. The driver must have sufficient actual side clearance before it stores the new plan. All other speed limits still apply.

The outside car can also draw level before the local driver can get a 9 m lead over the other car in its row. On a straight, the driver can try to get this lead by the time the outside car is 6 m ahead. The following conditions apply.

- The local driver must be off the brake, except for the check during partial braking below. The other car in the row must be moving towards the local lane. Both observed cars must be in the report.
- At the current speeds, the local car must have more than 6 m of lead when the other car enters its lane.
- The outside car must gain at least 12 m/s on the other car in the row.
- The driver checks the estimated 9 m lead at the formation speed limit. The other speed and brake limits still apply. The estimate does not guarantee the actual gap.

At the formation speed limit, calculate the time for the outside car to go from level to 6 m ahead.

- If the time is 0.6 s or less, check the current speed of the local car. If it is more than 0.3 m/s below the limit, the local car must gain on the other car in the row and get at least 9 m ahead without acceleration.
- If the time is more than 0.6 s, use a new measurement. There must be no indication of a turn by the other car in the row. Keep enough side clearance for the rear of the outside car to move towards the local car if it starts to turn away. The outside car must reach 6 m ahead within 2 s from its current position at the formation speed limit.
- During partial braking, the driver can repeat this slower pass check only with a new relay report of both cars. The current lead must exceed half the sum of the two car lengths plus 0.30 m. At the formation speed limit, the lead must reach 9 m when the outside car draws level. The check cannot start during full braking or cancel a brake request for a crossing.
- The necessary gap can open between measurements. If the driver already makes space for the same outside car, it can use a projected position for this speed check. Both relay IDs must be available. The last measurement of the other car in the row must show zero turn rate and no hard braking. Stop the projection 100 ms after receipt or when the car is absent from a report.
- For this slower pass, subtract 0.3 m/s from the lower of the current forward speed and the formation speed limit. At this speed, the local car must gain on the other car in the row. That car must enter the lane before the outside car draws level. The local car must have a lead of more than 6 m at entry and at least 9 m when the outside car is 6 m ahead.

For a fast outside pass, the driver can prepare to coast before it has the usual 0.30 m of clearance behind the car. To calculate clearance, subtract the sum of the two half-lengths from the distance between the car centres along the road. This clearance must be positive. The calculation does not include the effect of heading on the position of the corners. The driver calculates the lead again at 0.3 m/s below its current speed. It must have more than 0.30 m of clearance when the outside car is 6 m behind. It must have at least 9 m of lead when the outside car is 6 m ahead.

If reports from the other car in the row stop, the driver can continue this plan for up to 0.2 s. The same outside car must still approach on a parallel path. It must be within 6 m behind the local car or reach that distance within 0.2 s. The driver stops this correction if the outside car draws level or turns. This correction can prevent braking for the rear row. It cannot cancel a brake input or use a missing position to steer.

A short loss of reports can also cause heavy braking before the nose of the other car clears the local tail. In this case, the driver can keep its speed request for up to 0.2 s after the last check with both cars. The following conditions apply.

- The local car is on a straight with a row behind. It has a lead of less than the sum of the two half-lengths. It is already moving ahead without a brake input or a steering correction for the crossing.
- A recent relay measurement shows that the other car in the row has started to turn back towards a parallel heading. At the current lateral speed, the sides can meet within 0.3 s. The time to this point must exceed 0.2 s plus the transmission delay.
- At this point, the calculated clearance along the road is less than 0.10 m at current speeds. It must stay positive with a local speed loss of 0.3 m/s and the full speed of the other car along the road. The check includes the angle of the nose.
- A faster outside car approaches on a parallel path from at most 6 m behind. At the lower local speed, the estimated lead over the other car in the row must exceed the sum of the half-lengths plus 0.30 m when the outside car draws level. It must exceed 6 m when the outside car moves 6 m ahead.

For an earlier crossing, the sides can meet after 0.1 s plus the transmission delay and at or before 0.2 s plus the delay. In this interval, use these changes to the checks above.

- Use the lower local speed and the full speed of the other car along the road for both clearance checks at the crossing. The clearance must be more than zero and less than 0.10 m.
- Check the space for the tail of the outside car as for a close parallel pass. When that car draws level, require more than 0.10 m of clearance behind the local car. Include the angle of the nose in this check. Keep the 6 m check at the end of the pass.

If the report for the other car in the row stops, the driver requests at most its current speed. Only the same outside car can keep this request. Its race number and server ID must agree. The request stops if the outside car turns, draws level or disappears. It cannot cancel braking or supply a position for steering. When both reports return, the driver checks both cars again.

If the other car moves slowly across the lane, the driver can request up to 2.4 m of extra space. It checks that the road stays straight at the point where the local car can fit between the two observed cars. The extra space applies only during a close pass on the outside.

Each local car also checks the nearest local car ahead in its column on the grid. At the usual 9 m distance between centres, the speed target permits a closing speed of 5 m/s. At 6 m, the target is at most the speed of the car ahead. Both cars in a row use the lower of their two limits. The check continues if a report omits an observed car. It cannot prevent all contact with observed cars.

Under full braking, the driver can also steer away to let the other car cross in front. This check applies only if there is one observed car and it is in the same row. The driver must have at least 0.5 s of side clearance, including space for the nose. This movement does not give the driver permission to release the brake.

If the other car is already ahead, the driver can start this correction only during a request to give way. The other car must travel faster than 10 m/s and slower than 16.5 m/s along the road. The gap must be constant or increase more slowly than the other car moves across the road. This prevents an unnecessary steering input when the other car pulls away quickly.

If the other car slows to 10 m/s or less during the correction, the driver can continue to steer away. The other car must still be ahead, move faster than the local car and travel faster than 5 m/s along the road.

When a bend comes within 62 m, the driver can finish a correction if the road stays straight for two seconds. The driver uses the higher speed of the two cars for this check. Only a single local driver can hold the steering correction this way. A driver with a row behind can continue to brake.

If the other car can cross in front, the driver can apply the brakes. When a rear row sets the pace, a driver on the brake must draw level before it can move ahead of that row. In the last row, the driver checks the expected distance when the other car is 0.7 m from the lane centre.

With space on the outside and no row behind, the driver can let a slower car pass behind it. In this case, the crossing can start a new brake request only if the other car travels faster than 16.5 m/s. The driver checks an active request until the crossing ends. If the report omits this car, the driver cancels this request and the steering correction.

### An outside pass before a bend

The driver can already be braking when a bend comes within 62 m. A faster car can approach on the outside while the other car in the row crosses in front. The driver checks whether a return to formation speed would delay the outside pass until the bend. This check can extend braking only if there are at least two seconds of straight road at the higher speed of the two cars in the row.

If several cars can pass, the driver estimates when each car will reach a point 6 m ahead of the current position of the local car. It selects the car with the shortest time. For equal times, it selects the lower race number.

The driver lets the other car in the row move 6 m ahead. If the outside car turns away, the driver can keep braking while the other car still crosses in front. After the gap reaches 6 m, the driver can accelerate up to 5.5 m/s while the outside car passes. A lower speed limit still applies.

If the report omits either car during this move, the driver can keep the speed limit. It uses the current gap to the car in its row when available. If that car is missing, the driver uses 16.5 m/s for its speed to estimate the gap. It does not use an estimated position to steer. When the driver cancels the limit, a missing report cannot set it again.

The driver estimates how long the outside car needs to move 6 m ahead. For this time limit, it subtracts 5.5 m/s from the speed of the outside car. This allows for movement of the local car. The maximum is 3 s from the last step that confirmed the need for the pass. When both cars return, the driver checks their positions again. If a car disappears before the driver detects the crossing, contact is still possible.

### The inside car at a bend

At a bend entry, the centre of the inside car can fall behind while its nose is still alongside. The outside driver checks for a gradual turn towards its lane. It measures the movement across the straight approach to exclude the effect of the bend. If there is room to match speeds, the driver can include the movement of the nose in its prediction. This can start braking earlier.

The driver also checks the inside car in the same row before it releases the brake.

The cars must be closer together across the road than the two columns on the grid. On the straight before the bend, the inside car must move towards the outside lane at 0.9 m/s or more. When the road starts to turn, the driver can also check slower movements. It uses the direction of the approach to check that the inside car also moves across the road.

If the inside car is slower than the outside car and travels at less than 16.5 m/s along the road, it can still cross behind the outside car. In this case the driver requires at least 0.9 m/s of movement across the direction of the approach.

The driver compares the two paths at intervals of 0.1 s for up to 1.5 s. It follows its own lane at the current speed for this calculation. It uses the measured velocity and heading of the inside car. If the nose can still reach the rear of the outside car when the sides meet, the driver can keep the brake on. This check cannot start a new brake command.

At a bend exit, the driver can check up to three seconds ahead if the inside car in its row moves across the lane. The inside car must travel at least 16.5 m/s along the road. The driver checks the speed of that car separately. If the inside car slows down, the usual brake checks apply.

If a report omits the inside car, the driver stops this speed comparison. It keeps the speed reference for up to 10 ms of missing steps. The next report must include the same car number for the comparison.

The driver uses the relative speed to check if the nose of the inside car can stay alongside for 1.5 seconds after the centres pass. If the centres have already passed, the check starts at the current position.

For a partial grid with one-lap timing, the outside driver can steer away during hard braking in a bend. This requires an observed car that moves across from the inside. The driver checks the outside for local and observed traffic first. It can move the steering target up to 0.90 m towards the outside of the lane. A late lane change can still cause contact.

### Row spacing and formation speed

The driver allows 9 m between rows on the standard grid. The staggered short grid at Circuit of the Americas uses 14 m between rows. The driver uses the progress of the cars and the speed limits of both lanes to keep the rows together. An observed car that stops, leaves its row or disappears from the report cannot set the reference position of the formation.

When a car crosses behind its row partner, a driver in the next row can brake first. If the front driver also brakes to keep the rows together, the two paths can meet. The front rows can temporarily keep a higher speed. Each driver still obeys the speed limit, traffic ahead and the approach to green.

The driver checks whether the other car can fall 6 m behind within one second. It can also respond earlier if a local car follows the other car directly. The request for extra space decreases as the gap opens.

During formation, the driver can react immediately to a speed decrease of more than 0.05 m/s. A projected position does not give a new speed measurement. The driver uses the time between measurements to calculate the deceleration. Only a deceleration above 20 m/s² keeps this response active between reports.

The next measurement replaces the result. The result expires after 100 ms. If a car disappears from the report, the driver clears the result immediately. This check ends at green.

The bridge identifies the first step of each command automatically. If you use the Rust library directly, call `step_with_numbered_traffic` or `step_with_turn_estimates` for each new report. Use `step_with_projected_traffic` for the steps between reports. Keep the same race numbers.

In a bend the driver can move its steering target 0.8 m towards the outside when a slower car crosses behind it. The driver first checks for a third car on the outside. When normal spacing returns, the cars can still be short of the line at green. They must stay below 70 km/h.

With a single local car, this move requires exactly one observed car in the same row. The local car must lead by at least half its length. The driver checks whether the rear of the local car can clear the other car before the sides meet. The check includes the angle of the nose of the other car.

On a straight with a paired grid, the driver does not slow down to stay beside the other car in its row. In a bend, the two lanes have different lengths. The driver corrects the difference in progress if the other car follows its lane. It checks for obstacles and traffic in both cases. Missing or late reports can cause gaps.

On a staggered grid, the second car in each row starts 4.5 m behind the first car on the Native Engine path. If the first local driver has the second position in a row, the group limits its speed to keep this gap. The check needs a current report from the other car near its assigned lane. The group can follow a car that moves slowly. It does not use a forward speed of 0.05 m/s or less to follow that car.

During the first 9 m of the start, the controller first looks for a car within 0.5 m of the expected position. If the first report comes late, the other driver can be behind that position. In this case, the controller can also use a measurement of one driver who is still ahead of the first local car in that row. The driver must move forward within 0.5 m of the centre of the assigned lane. If two drivers meet these conditions, the controller does not select one. A projected position alone cannot start this additional check.

If the other car stays on its grid position, the group waits up to one second after release. It continues to wait if the car directly ahead in the same lane also stays on its grid position. The usual traffic checks still apply.

For a partial grid with `formationM`, the driver checks the other cars and keeps the rows together. It does not adjust the pace for a delayed signal.

For a partial grid without `formationM`, the driver calculates the distance it could travel from release to green at 70 km/h. If this distance is at least one lap and less than two laps, the driver adjusts its pace. It allows extra time for the final bends and distributes long delays over the lap. The last timing correction ends 120 m before the signal. Road and traffic limits still apply. The controller gives the green signal even if a car is late.

During this adjustment, a first gear ratio below the model value of 11.2 gives less force at the wheels. To compensate, the driver lets the clutch slip at low speed in first gear. The engine speed can increase by up to 16,000 rpm per second until it reaches the clutch target. At full throttle, a ratio of 8.4 or less gives a target of 4,800 rpm. These values are estimates. When the shaft reaches this speed, the clutch no longer slips. The measured gear ratios do not change.

The driver also increases the throttle response to a speed difference in first gear. The increase cannot exceed 50%. The grade correction and the brake control stay the same. These changes apply only when the controller adjusts the pace for one full formation lap. They do not change the release time or the green signal.

A single controller with all 24 slots sets the reference pace. It does not adjust the pace for a delayed signal. Short formations and schedules for two or more laps also use the usual formation pace.

## Replies

A successful reply has `ok: true`, `session`, `epoch`, `tick`, `stampMs`, `phase`, `cars` and `laps`. Until the [optional finish flag](#set-a-session-finish), the phase applies to the last completed step. The driver checks the clock at the start of each step. The initial phase is `hold`. In practice and qualifying it changes to `open` on the first step after release. In the two-car race example tick 1200 is still `hold`. Tick 1201 is `formation`. Tick 2801 is `green`.

Each car has a number, slot, position, speed, heading, wheel angles, engine speed, gear and control inputs. The distance `stationM` includes previous laps. The full formation signal is the origin for `stationM` and `heightM`. Rear rows start at negative distances on the full grid. With `--short-green`, a short grid can start at positive distances. The grade is the rise per horizontal metre.

For a local `grid` command, the first timed lap starts at or after green. On a server grid, a car can cross the start line after release and before green. The driver keeps this start time if the first sector ends at or after green. Each car uses its own clock. A formation lap does not increase the lap count.

A car has a `completed` count and a `bestMs` value. This value is null until the first valid lap. Each lap event includes the number, slot, three sector times, elapsed time and validity. The `finishMs` value is the time from session entry. It includes the hold and does not wrap.

An invalid command returns `ok: false` and an error message. It leaves the clock and cars unchanged. A simulation error stops the current session. Send `grid`, `race`, `pits` or `pitclock` with a higher epoch to start again.

## Run more laps

Continue to send `advance` commands with the same epoch. Do not send a new `grid` for each lap. The driver reuses the road on each lap. It keeps the vehicle state, wheel angles, total distance and timing for each car. A formation lap uses the same road. It does not count as a timed lap.

Without a time limit, the driver stays in the race after green until a new grid, a stop or an error. A return of the clock to zero does not start another formation lap. The driver rejects changes to the grid after release.

For a ten-lap test, omit both time limits. Read `completed` for each car. Continue until all cars have at least ten laps. A faster car can start another lap while the last car finishes. Read `laps` in every reply to keep all the results. The driver stores the best time for each car in memory.

The offline viewer still ends after two timed laps. The field command does not connect to a server. Contact or a wheel outside the road can stop the simulation.

## Check the results

To check three first gear ratios on **Mixed**, run this test. Two controllers each drive 12 cars. The test checks the speed, the position at the green signal, contact and two valid laps for each car.

```powershell
cargo test --manifest-path .\rust-bridge\Cargo.toml --no-default-features --locked --profile release-test --test shared_circuit -- --ignored --exact full_grid_with_calibrated_first_gears
```

To compare 24 cars with the offline viewer on **Mixed**, run the following test.

```powershell
cargo test --manifest-path .\rust-bridge\Cargo.toml --no-default-features --locked --profile release-test --lib independent::checks::mixed_field --target-dir .\target\field -- --ignored --nocapture
```

To test a full formation lap and ten timed laps with 24 cars, run the following test. It checks the approach speed, clock, sector times, lap sequence, distance and wheel angles. It prints a message each time the last car completes a lap.

```powershell
cargo test --manifest-path .\rust-bridge\Cargo.toml --no-default-features --locked --profile release-test --lib independent::checks::continuous::mixed --target-dir .\target\field -- --exact --ignored --nocapture
```
