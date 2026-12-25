# Measure a circuit for Game Engine

Use this checklist for one layout at a time. **Native Engine** has measurements for 25 layouts. **Game Engine** has a reference profile for Misano and an experimental profile for Nürburgring GP. The launcher can check a profile. It cannot build a scene from a drive or a saved session.

## Prepare the field

During setup and at session start, the Game Engine reports the number of road surfaces that it loaded. In `status.json`, check `phase` = `loading-world` and `stage` = `circuit`. The first report for this stage has no count. After the first surface, `surfacesLoaded` gives the number of complete surfaces. The field `total` gives the number of surfaces in the profile. The field `elapsedMs` gives the time in milliseconds since the driver started setup.

The progress bar shows the fraction of road geometry that is complete. The driver counts the triangles in complete surfaces (`trianglesLoaded`) and in all surfaces (`trianglesTotal`). One large surface can contain more triangles than many small surfaces. If an older driver gives only surface counts, the bar uses those counts.

Close programs that lock `status.json`. During setup, the driver can repeat a progress update up to eight times after a Windows access or sharing error. It checks for a stop request before each attempt. If the error continues, setup stops. The driver does not add these retries during a race.

The bar does not give the remaining time. After the last surface, the driver must still prepare the cars and check the physics rate.

### Check a delay in the Game Engine

Use the local `status.json` file. The initial rate check uses all 24 cars, including when you request fewer cars. The check measures 800 steps after warmup. Divide 800000 by `measuredHz` to get the elapsed time in milliseconds. Compare this time with `preflightWorkerCpuMs`.

During a session, use the last 12 samples in `recentPhysicsClock`. Each sample covers approximately two seconds. If the worker stops with `fell-behind-real-time`, also check `finalInterval`. This partial interval can contain a delay without a completed step.

The worker stops if the delay exceeds two seconds. The application shows the delay, the elapsed time and the last known phase. The phase identifies the last control update. It does not identify the cause of the delay.

- Read `elapsedS` for the time from the start of the driving loop to the check that stopped it. This time includes the wait for connections. It excludes the initial rate check and file closure.
- Compare `tick` at the stop with `lastControl.tick` at the control update. Use `lastControl.clockMs` for the simulation time at that update. The update can precede the stop.
- Check `lastControl.sessionIndex` and `sessionKind`. The known types are practice (0), qualifying (4) and race (10). Only a race has a numeric `phase`. Values 0 and 1 indicate the grid. Values 2 and 3 indicate formation. Value 4 indicates racing. Values 5 to 7 indicate the end of the race.
- Use `lastControl.greenMs` for the scheduled signal if available. The control schedule can use the later signal from another connection. If no schedule is available at the last check or no cars remain, `lastControl` is null.

Use these values in each interval.

- Compare `steps`, `intervalMs` and `lagMs`. Each completed step advances the simulation by 2.5 ms.
- `workerCpuMs` is the CPU time that Windows reports for the worker thread in this interval. A missing measurement gives `null`. This value does not include the CPU time of other threads.
- `stageElapsedMs` gives elapsed times for control, network and grid updates, release and view updates, the simulation step, vehicle checks, timing and transmission. The `idle` time includes the wait for the next step. A stage can be absent. The totals exclude time between measurements.
- `stagePeaksMs.physics` includes release and view updates. Use `stageElapsedMs.simulationStep` for the simulation step alone.
- `stageWorkerCpuMs` gives the CPU time of the worker thread for each stage. If a counter is missing or decreases, the total for that stage is `null`. Windows can report zero CPU time for a short call. Use the totals for several intervals before you compare short calls.

If `networkAndGrid` takes a long time, check `networkParts` in the same interval. Each entry gives the number of calls, the total elapsed time and the total worker CPU time. The `longest` entry gives the tick, elapsed time and worker CPU time for the same call. The two times are in milliseconds. A tick identifies the simulation step. The times for these parts are already in `networkAndGrid`. Do not add them to the stage totals.

| Part | Operation |
| --- | --- |
| `sendLoss` | Prepare the update and remove connections after a transmission error. |
| `peerPoll` | Get the local car list and check the connections for incoming data. |
| `receiveLoss` | Remove connections after a reception error. |
| `sessionTransition` | Check the session and apply the grid if necessary. |
| `externalCars` | Get the current car list and update the cars from other controllers. |

The worker checks these parts only when a network update is due. If all connections close, the last two parts can be absent. The counters do not give a count of lost connections.

Check several intervals. The difference between elapsed time and worker CPU time alone does not identify the cause of a delay.

### Check the worker priority on Windows

If the delay reaches 100 ms with a connected driver, the Game Engine can increase the priority of the simulation thread from Normal to Above Normal. The process and the thread must both start the change at normal priority. The application does not change the process priority or the start rate check.

The worker requests normal priority again after two seconds with a delay of 25 ms or less. It also requests this change when no drivers remain or when the worker exits. The two-second stop limit stays in effect.

Read `workerPriority` in the local status file. The field `raises` gives the number of successful increases. The field `restorePending` shows that the worker still has a request to restore normal priority. It does not measure the current priority. If the worker cannot make a change, it sets `disabled` and stops automatic changes. If necessary, it tries to restore normal priority once more at exit. It only requests this change if the thread still has Above Normal priority.

### Prepare the local measurement

- [ ] Record the layout ID, game version, car models, weather and track conditions. Keep all recordings, saves and profiles outside Git.
- [ ] Use a licensed installation. Let the loader read the installed racing line in place. Do not copy game files, meshes or material data into the survey.
- [ ] Start an offline weekend with one player and 24 AI drivers. Keep the same field for qualifying and the race.

## Measure the road and pits

- [ ] Check the existing [height and sector measurements](local-outlines.md) and [pit positions](measured-pits.md). Mark estimated points for a second check.
- [ ] Record separate passes near both edges and through the centre. Include kerbs, pit entry, the lane, each box and the exit. Use metres and one coordinate system. Record ground contact positions where available. A car's body height alone cannot give the road height.
- [ ] Measure the slope across the road, surface boundaries, braking points, speed limit lines and merge point. Build a mesh from the survey points. Check heights and slopes against a separate drive.

## Measure road height from tyre contacts

Use `measure_surface` to find gaps before you build a scene. Use separate drives on the same circuit. Keep the files in a local folder outside Git. For each drive, prepare a gzip file with a CSV header. Use a comma as the field separator. Use a point for decimals.

```text
t,id,u,lat,left,right,corner,x,y,z,load,category,course,pit
```

- Use one row per tyre and sample. Use finite numbers. Use an unsigned integer for the car ID, corner (0 to 3) and category. Use 0 or 1 for each flag.
- Supply the tyre contact point in metres. Do not use the wheel centre as the contact point. If you estimate a height from a wheel centre, use the radius under load. Check the estimate on a separate drive. The second coordinate is the height. Use the same reference system for all drives.
- The tool selects contacts with a load above 0 N and below 100 000 N. The category must be 1. Select the course and pit flags with one of the modes below.
- The tool checks the other columns for valid numbers. It does not use them for the height estimate.

| Mode | Course flag | Pit flag |
| --- | --- | --- |
| `road` | 1 | 0 |
| `pit` | 1 | 1 |
| `outside` | 0 | 0 |

Keep these areas separate. For example, a car can leave the pit speed limit area before it joins the circuit. The flags alone do not identify the pit route or the track limits.

The first input after the output path is the check drive. The other inputs supply the points for the calculation. The tool checks the file paths. You must check that the recordings are independent.

```powershell
cargo run --locked --release --manifest-path .\rust-bridge\Cargo.toml --example measure_surface -- road D:\Local\road.private.json.gz D:\Local\check.csv.gz D:\Local\race.csv.gz D:\Local\practice.csv.gz
```

The tool fits a plane at each metre. It first uses a radius of 1.5 to 4 m. The nearest point must be within 1.5 m. The tool rejects a plane if the slope or the differences in height are too large.

For a missing road height, the tool can try a radius of 1 m. All four adjacent heights must be available from the first calculation. Each quadrant must contain at least eight points in the circle. At least one point must be within 0.25 m of the centre. The same plane limits apply. The tool does not use this procedure for the pit lane or for areas outside the road.

Each complete square has two triangles. The check uses the same diagonal as the output.

The tool writes a new gzip file with a JSON report and a list of tiles. Each tile has vertices and zero-based indices. `checked` and `missing` count contacts on the check drive. The height errors in millimetres apply only to the checked contacts. The report cannot establish coverage at unmeasured locations. Inspect gaps and large errors before you use the measurements. The output has no surface properties, walls or vehicle records. Do not use it as a scene cache.

## Record the field and timing

- [ ] Make three qualifying saves. Record the session start, the cars in their boxes and the field on track. Keep matching H, P, R and U files for each save. Match each car to its driver and box.
- [ ] Check the last valid splits across the moving field. Require one consistent position for each gate, with `0 < S1 < S2 < finish <= 1`. Use the measured finish even if it comes before the end of the racing line. If the save lacks a gate, take another save or use the procedure below.
- [ ] Keep the race H, P and R files with the qualifying order. Record all 25 starting positions, row sides, stopped vehicle states, formation changes and release point.

### Complete a partial set of sector markers

The usual procedure uses one moving qualifying save. Keep that procedure if the save contains all three gates. The single-file reader always requires all three gates.

If the cars cross the timing lines in a group, one save can miss a gate. In this case, use two moving saves from the same qualifying session. Check that the circuit, car IDs and assignments agree. Keep the first set of files unchanged. Use independent practice observations for `timingSamples`. Supply 5 to 24 positions per sector. The maximum spread is 0.0005 of a lap. Only an exact finish at the wrap permits an empty last list.

In the local scene, add an optional top-level `markerSupplement` object. Set `track` to the circuit ID. In `observations`, supply one row per selected car from the second save. Use at least two different cars for each sector that you include. Use only confirmed splits with a set timestamp. Keep the files and observations out of Git.

| Field | Source in the second save |
| --- | --- |
| `carId` | Use the same ID in the two files. Use IDs 1 to 24. |
| `nextSplitId` | Use 1 after sector 1, 2 after sector 2 or 0 after the finish. |
| `lastSplitNpos` | Use the saved position. Do not replace it with a practice measurement. |
| `splitMs` | Use the nonnegative last split time in milliseconds. |
| `lapStartMs` | Use the lap start time in milliseconds, or null if it is unavailable. |
| `armLap` | Use the recorded Boolean value. |

The moving save must supply at least one marker. The additional positions must agree with that save and the practice measurements. At the finish, the lap start time must equal the split time and `armLap` must be false. A confirmed finish at zero is equivalent to a finish at one. Reject incomplete or inconsistent results. Check all three gates against separate qualifying and race laps before you use the profile.

## Check the recorded start

Use `mode` for a measured driver mode. Use `gridSlot` and `gridSide` together for each AI car in the first formation sample. Do not mix those values with the older fields for the same car. Keep the original position for each car. If the grid crosses position zero, the next car can have a higher position value. The check uses the qualifying order and requires the grid to occupy less than half a lap.

Set the test path as described in [BUILDING.md](../BUILDING.md#check-the-installed-circuits). Select the P file from the moving field. Keep the H, R and U files in the same folder. Use the same number for all four files.

```powershell
$env:ACC_BOT_TEST_ROLLING = 'D:\Local\profiles\zolder\flying\checkpoint\3P.json'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib read_measured_sector_lines -- --ignored --nocapture
```

The test shows three positions as fractions of a lap. At the end of the racing line, two cars can report the same finish as 0 and 1. The reader uses 1 for a confirmed finish at 0. The split time must equal the lap start time and `armLap` must be false. The reader does not round other positions.

Select the race folder and the circuit ID.

```powershell
$env:ACC_BOT_TEST_RACE = 'D:\Local\profiles\spa\race-start'
$env:ACC_BOT_TEST_CIRCUIT = 'spa'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib check_recorded_start -- --ignored --nocapture
```

This test checks the recorded order, sides, driver modes and start sequence. It does not check the road surface or run a car.

## Check the start positions before you build the scene

Keep the race path and circuit ID from the previous check. For each car, measure the four tyre contact points while the car is stationary on the grid. Use one sample for all 25 cars. Save a local JSON object with two arrays.

- `vertices` contains 100 positions in metres. Each position is an array of three numbers, `[x, y, z]`. The second value is the height. Put the four points for car ID 0 first. Continue in order of car ID through 24. Use the original car IDs even if the qualifying order changes.
- `indices` contains 150 zero-based vertex indices. For each car, use its four points to make two triangles. Put three indices for each triangle in this array. Both normals must point up. The two triangles must have a common diagonal.

```powershell
$env:ACC_BOT_TEST_GRID_FLOOR = 'D:\Local\measurements\grid-floor.private.json'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib measured_grid_floor_placements -- --ignored --nocapture
```

The test puts each of the 24 AI cars in all 25 positions. It checks the grid side and track position. It compares the positions, orientations and velocities of the car body, tank and four suspension bodies in the local road frame. It checks the floor below the centre of the car. It does not simulate a start or check tyre contact after the move. Do not use the 25 measured areas as a circuit surface.

## Use the installed racing line

For a measured profile, put the SHA-256 of the local racing line in `scene.lane.cacheSHA256`. Supply the measured `length` in metres and the closed circuit flag `flag78`. Use one of these two formats.

- For a new profile, put seven arrays in `scene.lane.calibration.columns`. Supply one finite number per node in each array. Use the node order of the installed line. The arrays set fields 18, 19, 20, 22, 23, 25 and 26 in this order. Field numbers start at zero. The loader keeps the installed positions and all other fields. Omit `nodes` and `metadataU32`.
- For an existing full profile, keep both `nodes` and `metadataU32`. Omit `calibration`. The loader checks each position against the installed line.

The loader checks the file hash and the line length for both formats. A valid file does not confirm the accuracy of the measurements. Check them with a separate drive.

## Run the offline driving tests

Use a complete local profile with a separate `session-start` folder. For Misano, use the separate commands below. Install Windows Hypervisor Platform. Add the folder with the matching runtime library to the process path. The name of the profile folder must be the circuit ID.

```powershell
$env:ACC_BOT_TEST_GAME = 'D:\Games\Assetto Corsa Competizione\AC2\Binaries\Win64\AC2-Win64-Shipping.exe'
$env:ACC_BOT_TEST_PROFILE = 'D:\Local\profiles\spa'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test measured_circuit_ -- --ignored --nocapture --test-threads 1
```

The commands use your own files. The example path does not indicate support for that circuit.

### Check two different times for the green signal at Austin

Select a local `cota` profile or use the compiled circuit procedure below. Run this test with 24 cars.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test different_green_times_at_austin -- --ignored --nocapture --test-threads 1
```

The test gives 22 cars an early time for green. The other two cars have the recorded time. After 400 ms, 20 cars get the correction. The test checks the speed limit on each of the 380 steps between the two times. It checks the release at the recorded time and the first race lap. The test uses local schedules. It does not measure network delay.

### Check the left boundary at Austin

Run the clock tests without a game installation.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test course::support_tests::austin
```

Two reference laps at Austin had a negative left margin near 69% of the lap. The game recorded a personal best in practice and a race lap with no limit flag. The measured margins were −37 mm and −152 mm. All four tyres had load and road contact at those observations. The reference samples do not give the exact duration of the change.

The Game Engine clock checks this section from 68.93% to 69.02% of the lap. It can defer a left margin error of up to 155 mm. The left width must be 0.75 to 1.8 m. The right width must be 20 to 22 m. All four tyres must have load and road contact at each step. The car must move forward. The clock must receive a sample every 10 ms. Both ends of the interval must be inside the limits. The interval including those ends cannot exceed 140 ms or 3.5 m. It cannot cross a timing line.

These are local test limits. If a check fails, the clock keeps the first outside sample. The controls continue to use the original observations.

### Test a compiled circuit

Use this procedure to test the binary input to the portable build. Use one circuit per process. Keep the input folder and the binary file private. Do not use the reduced circuit folder as a full profile.

1. Set `ACC_BOT_TEST_GAME` and the runtime library path as above.
2. Compile the local reference folder. Use a new output file outside the input folder.
3. Clear `ACC_BOT_TEST_PROFILE`. Set the pack path and the circuit ID.
4. Run the test. The driver reads the selected profile from memory. It checks the game installation and the circuit data as it does in the portable build.

```powershell
cargo run --locked --release --manifest-path .\rust-client\Cargo.toml --example pack_references -- 'D:\Local\references' 'D:\Local\test.bin' 'D:\Games\Assetto Corsa Competizione'
if ($LASTEXITCODE) { throw 'Cannot compile the local references.' }
$env:ACC_BOT_TEST_PROFILE = $null
$env:ACC_BOT_TEST_PACK = 'D:\Local\test.bin'
$env:ACC_BOT_TEST_PACK_TRACK = 'spa'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test measured_race_lap -- --ignored --nocapture --test-threads 1
```

To measure the load time only, use the same pack variables and replace `measured_race_lap` with `packed_circuit_load`. This test also accepts a packed Misano profile. It starts the timer after it mounts the pack. It prepares 24 cars and checks their initial positions. It does not start a race or connect to a server. Use the same PC and pack for each comparison.

Use the same two pack variables for `measured_circuit_start`, `recorded_circuit_start`, `measured_circuit_lap`, `all_box_departures` and `full_field_qualifying`. For Misano, use the separate tests below. To use a full profile again, clear both pack variables and set `ACC_BOT_TEST_PROFILE`. Run the launcher setup check separately to verify the executable.

### Check the driving results

Game Engine uses 24 moving cars for its speed check. It then suspends the field and selects a separate driver for each car. This keeps brake and steering commands from the check out of the first pit departure. The worker checks the car and driver pairs before it opens a connection. These tests use the same change of drivers.

- `measured_circuit_start` checks 24 drivers. It assigns pit positions in practice and qualifying. It releases three cars in each session. It starts the field on the grid with one vacant position. The test uses the recorded times for the start commands and the position of the simulated leader for close order. It checks all five modes, movement after green and the 70 km/h limit in close order. It puts the cars back in the pits after the test.
- `contact_free_formation` runs the start test with a contact check. It uses the same grid option as `measured_race_lap`. The test fails if two local car bodies touch before green. It reports the race numbers, driver IDs, grid slots, first and last steps, and number of steps with contact for each pair. Step 0 starts at the initial grid sample. Each step takes 2.5 ms. A pair can have several contacts in one step or gaps between steps. The count gives the number of affected steps. It does not give the number of collisions. The check excludes the road, barriers and contacts after green.
- `recorded_circuit_start` repeats the start test with the grid order from the local recording. It matches the race number and the car model. The recording must have a simulated driver on pole. Compare the two tests to find problems that occur only with some grid assignments. The server still assigns the positions in an online session.
- `measured_circuit_lap` releases one car from box 2. It checks for a pit exit and a valid lap with three sector times within the time limit in the table.

The grid reference and the local simulation can use different clocks. When the driver takes a grid slot, a past control event in the reference can have a time later than the local clock. This can limit the steering response.

To correct this time, set the top-level field `alignGridControlTime` to `true` in the local Game Engine scene. The event time must be at or before the reference time and later than the local time. Only then does the Game Engine subtract the age of the event from the local time. The minimum result is zero. If the field is absent or `false`, the recorded time stays in use. The distance control has a separate setting.

Update the scene hash in the local profile. Test the formation and the first race lap with both the recorded order and a different grid order. Compare contacts and valid laps before you distribute an updated profile. A change in steering during formation can change the gaps between cars after green. The start signal, lap timing rules and pit assignments stay the same.

Use these limits in seconds of simulation time. The single-car and qualifying tests include the lap out of the pits. The race limit starts at green. A car can be past the timing line at green and need nearly two laps to complete a timed lap.

| Circuit | Single car | Qualifying | One race lap after green | Three race laps after green |
| --- | ---: | ---: | ---: | ---: |
| Nürburgring 24h | 1,500 | 1,622 | 1,500 | 3,000 |
| All other circuits in these tests, including Nürburgring GP | 600 | 722 | 1,200 | 1,800 |

The pit departure and stationary car checks have the same limits on all circuits. The table gives test limits only. It does not show which circuits are available in the release.

For both start tests, check the output for each car. The maximum speed in close order (`peak`) must be between 60 and 70 km/h, inclusive. The distance between the positions two seconds before green and at green (`last2s`) must be at least 20 m. The second check can detect a car that stops after it reaches the target speed. These limits apply to the offline tests only.

To check the first timed race lap for each of the 24 cars, use the same profile. The test includes the start checks. A car can cross the start line after release and before green if it completes the first sector at or after green. The test compares all three sector times with the crossing times. It checks that the driver accepts all three reports for one lap. The test sends no data to a server. It keeps the first complete lap, even if it is invalid. At least one car must have a valid lap. The test then ends the grid session and checks each assigned pit position. It does not test the drive into the pits.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test measured_race_lap -- --ignored --nocapture --test-threads 1
```

If the timing line goes through the grid, check each assigned position separately. A car that starts before the line uses its own crossing time. A car that starts past the line in sector one can have a short opening lap. Check this procedure for each such car, including a car that changed its grid position after qualifying.

The Game Engine must observe the same start signal in two consecutive samples, one before green and one at or after green. The car must move forward from close formation. The clock measures the first interval from the signal to the first sector line. It then measures the other two sectors. The driver sends a lap report only after the car crosses the finish line. This short lap cannot set a best time.

The test prints this result as `opening lap`. It checks the three sectors and the time from green. The first full lap starts at this finish. The short lap does not replace a full lap in the test. The driver does not use the signal to replace a missing measurement.

The single and three lap race tests also check the measured track width from green until the required finish for each car. A car can move slowly outside the track for a long time. The test fails after 20 seconds of consecutive samples at or beyond an edge. A gap, an in-bounds sample, a sample with no valid width or a pit flag resets this check. This check does not change the lap result or the controls.

### Check three consecutive race laps

Use the same profile and grid as for the single lap test. Run this test separately.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test three_race_laps -- --ignored --nocapture --test-threads 1
```

The test checks three timed laps for each of the 24 cars. It checks the sector order, the times and the number of valid laps. Each subsequent lap must start at the previous finish time. The test keeps the first lap result for the start check. A stop of 20 seconds before the third finish causes a failure. The log gives each lap result and the number of cars with a valid time. A pass requires at least one valid first lap. Check the count in the log to see if all cars set a valid time.

At the last required finish for each car, the race tests report the longest continuous interval outside the measured track width. The log gives the race number, driver ID, duration in milliseconds and the first and last physics steps. The duration is the time between the first and last samples. The tests sample every 10 ms. If two intervals have the same duration, the log gives the first one. If no two consecutive samples are outside the track, there is no interval to report.

### Check a change from the grid to the pit at Austin

Select the Austin profile or circuit pack. Run the two tests separately.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test hold_the_grid_after_a_rolling_session -- --ignored --nocapture --test-threads 1
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test leave_the_pit_while_other_cars_wait_on_the_grid -- --ignored --nocapture --test-threads 1
```

The first test checks two starts with 15 cars. The second test moves the car in slot 5 to pit box 2 after one second. The test then releases this car from the box. In eight seconds, it must move more than 2 m. The cars in slots 4 and 6 must stay within 0.2 m of their grid positions during the full test. The test checks the brake command for each driver. It does not connect to a server.

### Check car contacts during a race

Run this optional test separately. Use the same profile and grid as for the three-lap test.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test contact_free_race -- --ignored --nocapture --test-threads 1
```

The test adds a contact check to the three-lap test. It fails if two local car bodies touch during formation or during the race. It excludes the road and barriers. Each pair stays under observation through the step when the lap monitor first records the required finish of either car. The monitor reads the lap clock every 10 ms. Other pairs stay under observation until their respective finishes.

The test prints the first contact for each pair during formation and again during the race. If the test stops before the final summaries, use these lines to identify the cars and the step. A first contact does not give the duration of contact.

Read the two summaries separately. Formation step 0 starts on the grid. Race step 1 is the first physics step after green. Each step takes 2.5 ms. A contact across green contributes to both summaries. Each pair contributes at most one count per step. The first and last steps can include gaps. The count gives the number of steps with contact. It does not give the number of collisions.

For each pair, the next line gives the number of contact intervals. Each interval contains consecutive steps with contact. A step without contact ends the interval. The line also gives the length and the start step of the longest interval. If two intervals have the same maximum length, the test shows the first one. For example, contact at steps 3, 4 and 8 gives two intervals. The longest interval starts at step 3 and lasts 2 steps (5 ms).

### Compare two race grids

The `contact_free_formation`, `contact_free_race`, `measured_race_lap` and `three_race_laps` tests use slots 1 through 23 and slot 25 by default. To repeat the test with different traffic, set `ACC_BOT_TEST_RACE_GRID`. Supply 24 different slot numbers from 1 to 25 in ascending order of local driver ID. Slot 1 can be empty.

The Game Engine uses the local car with the lowest assigned slot number to start close order. If a local car has slot 1, the driver uses its position directly. Otherwise, the driver adds the initial distance from that slot to slot 1. This gives the same approach distance from each slot, even if the grid crosses the timing line. This calculation does not measure the position of a remote car. It does not change the grid, the timing lines or the green signal.

To check a start without a local car on pole, use slots 2 through 25. Check that the log shows mode 6 before green. Check the speed of each car in close order.

If a remote driver has pole, the server can announce green before the first local car gets to the recorded close point. In the last second before the specified green time, the Game Engine also permits close order for a released field with a valid position. The signal does not release a stationary grid or change the green time.

This example puts the first driver in slot 25 and the second driver on pole. Slot 2 stays empty. The test prints each assignment before the start. Compare the first failed check, the sector times and the lap status for each driver ID. Only these two offline race tests use this setting.

```powershell
$env:ACC_BOT_TEST_RACE_GRID = '25,1,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24'
try {
    cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test measured_race_lap -- --ignored --nocapture --test-threads 1
} finally {
    Remove-Item Env:ACC_BOT_TEST_RACE_GRID
}
```

### Check pit boxes and qualifying laps

To test all 25 pit boxes, run this command with the same files.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test all_box_departures -- --ignored --nocapture
```

The test releases 24 cars at intervals of three seconds. It then uses one car for box 25. Each car must leave the pit surface, reach the road and travel at least 500 m. Both driving tests require a sample with four loaded tyres off the pit surface and a valid course verdict on the same tick. The box test stops if a car stays still for 20 seconds. The test does not simulate other players at the pit exit.

To check lap times for a full field, use the same full profile or the compiled circuit.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test full_field_qualifying -- --ignored --nocapture
```

The test releases 24 cars from boxes 1 to 24 at intervals of three seconds. Each car must pass the departure checks and complete a valid lap. The test checks the sector order, the three sector times and the finish time for each valid lap. An invalid lap does not stop the test. The test stops when all cars pass or at the time limit in the table. The output identifies cars by race number.

To check for problems after the first valid lap, use the same profile and run this separate test.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test repeated_qualifying_laps -- --ignored --nocapture
```

Each car must complete at least three laps and set at least one valid time. The test continues if a car has no valid time after three laps. The time limit is 1,322 seconds of simulation time, or 3,122 seconds on the Nürburgring 24h circuit. The test uses the same pit boxes, release intervals and stop checks as the first test.

Both qualifying tests report each finish. If the field reaches the time limit, the test fails. The incomplete results show the best valid time for each driver. For a driver without a valid time, check the number of completed laps. The test does not give a grid for an incomplete field.

After either qualifying test passes, read the best valid time for each driver. The result includes all valid laps up to the end of the test. A driver can improve the time after the first valid lap.

To repeat the race test with this order, copy the numbers after `ACC_BOT_TEST_RACE_GRID=` into the variable in the example above. Use the same profile. The fastest driver gets slot 1. For equal times, the lower local driver ID comes first. Slot 25 stays empty. The list gives the slots in ascending order of driver ID. This test order does not change the slots that a server assigns.

For each finish, check the attempt number, the finish timestamp in milliseconds, the three sector times and the validity for the best time. A successful test can include invalid laps. Compare the limit reports for each attempt.

In the offline race and qualifying tests, check the first sample that caused a track limit report.

- `Outside the measured width` means that the lateral offset reached or exceeded a side limit. The width check occurs first.
- `Fewer than two loaded tyres on the road` means that the car passed the width check. At least two tyres had a load. Fewer than two of these tyres touched a surface that the profile identifies as road.

The report identifies the check that failed. It does not give the cause of the failure. The tests use the same lap rules as the application.

For the Game Engine, read `lastMeasuredLap.issue.limitSample` in the car entry in `status.json`. In the offline race and qualifying tests, look for `First limit sample`. This optional record uses the same physics tick as the first failed track limit check. Compare `loadedTyres` with `roadTyres`. The second count includes only loaded tyres on the road. The distances `leftMarginM` and `rightMarginM` are in metres. A negative value puts the centre of the car beyond that limit. Zero puts the centre on the limit.

For example, a car can exceed the right limit with four loaded tyres on the road. Another car can stay between the two limits with all four tyres off the road. Keep these cases separate. If the sample is absent, do not assume that the tyre count was zero. These measurements do not change the lap result.

For a lap with the reason `Missing evidence`, check `lastMeasuredLap.issue.missingSurface`. In the offline race and qualifying tests, look for `Missing surface`. This optional record identifies a loaded tyre with no surface data at the step that determined the result. It gives the two distances and the tyre counts described above. The count `loadedTyres` includes the tyres with no surface data. The count `missingTyres` gives their number. Do not count these tyres as off the road.

For example, a report can show four loaded tyres, three tyres on the road and one tyre with no surface data. If the read was incomplete or the load was invalid, the record is absent. A later track limit failure can determine the result instead. In that case, check `limitSample`.

For `Missing evidence`, check `missingSurface.consecutiveSamples`. This count starts at the first sample that determined the lap result. Each sample in the interval must have a valid load and an unknown surface for at least one loaded tyre. The tyre can change. The tyre states and distances describe the first sample only. A gap, an incomplete reading, a different result or the end of the lap stops the count. Three consecutive samples span 20 ms. One sample gives no duration. An older record can omit this count.

For a lap with the reason `Fewer than two loaded tyres`, check `lastMeasuredLap.issue.lowLoad`. This optional record gives the distances and the tyre counts at the first sample that determined the result. If the timing system accepts a short loss of load, that loss does not give a lap issue.

### Check how long the condition continued

In the driver list, put the pointer on the lap reason. **First failed check** shows one sample. **First interval** shows consecutive samples with the same failure, starting at that sample. A different failure, a good sample, a gap or an incomplete reading ends the interval. The report stops at the finish. A later failure on the same lap does not extend the interval.

For a track limit or a low load, use `lastMeasuredLap.issue.limitInterval` in the status file or `First failed interval` in the offline race and qualifying logs.

- `samples` is the number of observations at 10 ms intervals. For 16 samples, the time between the first and last samples is 150 ms. One sample gives no duration.
- `minLoadedTyres` and `minRoadTyres` are the lowest counts of loaded tyres and loaded tyres on the road. These counts can occur at different times.
- `minMarginM` is the smallest distance to either side limit in metres. A negative value gives the maximum distance beyond a limit.
- `allOffRoadSamples` counts only observations with all four tyres loaded and all four off the road.

The report gives no information about movement between samples. It does not change the lap result.

### Check a short loss of load

The usual limits for a short loss of load are 60 ms and 4 m. At the Mount Panorama crest only, the Game Engine can accept an interval of up to 110 ms and 7 m. Both limits include the samples at the start and the end. These limits come from local measurements. They do not specify the rules of a race server.

For the longer interval, check all these conditions.

- The car stays between 52.6% and 52.8% of the lap. The upper limit is exclusive. The centre of the car stays at least 3 m from each edge. All four surface records show road.
- Only the rear tyres have load at the start. All four tyres lose load for one continuous period of 3 to 8 samples. At least one sample in the interval shows one loaded tyre. At the end, at least two tyres have load. One or both front tyres must have load.
- The car moves forward. The body moves 0.30 to 0.90 m in the horizontal plane and down 1 to 6 cm per 10 ms sample. No sample is missing. The car does not cross a timing line in the interval.

The check affects only the lap decision. The driver still gets the original tyre data. A later track limit violation can still invalidate the lap.

At Paul Ricard, the Game Engine checks for a short loss of load on one front tyre in three sections. The limits include the two samples with full load. All samples must be in the same section.

| Section of the lap | Front tyre | Minimum distance from each edge | Maximum time | Maximum distance along the circuit |
| --- | --- | --- | --- | --- |
| From 33.9% to less than 34.1% | Left | 2 m | 50 ms | 3 m |
| From 69.42% to 69.59% | Right | 3.5 m | 50 ms | 3.5 m |
| From 69.62% to 69.72% | Right | 3 m | 80 ms | 5 m |

- All four tyres must have load before and after the interval. Only the specified front tyre can lose load.
- In the first section for the right tyre, at least one sample with no load must occur from 69.45% to less than 69.57% of the lap. In the second section for this tyre, the range is from 69.64% to less than 69.70%.
- At each sample, both tyres on the specified side must show road. Both tyres on the other side must show a surface outside the road. All four surface records must be available. A pit surface is not permitted. Measure the distance to each edge from the centre of the car.
- The car must move forward by a maximum of 1 m per 10 ms sample. No sample can be missing. The car must not cross a timing line.

If a condition fails, the timing system keeps the first track limit observation. This check does not change the tyre data for the driver.

In the garage, put the pointer on the reason for the last measured lap. If the report includes `tyreStates`, the display gives the state of each tyre. The order in the file is front left, front right, rear left and rear right.

| Value in the file | Meaning |
| --- | --- |
| `road` | The tyre had load on the road. |
| `offRoad` | The tyre had load off the road. |
| `noLoad` | The measured load was zero. Do not use this value to identify the surface. |
| `missingSurface` | The tyre had load. The surface data was missing. |

Earlier reports can give only the totals. Do not use a total to identify a specific tyre. These reports do not change the lap time or the result.

These tests use no server. Check a full race lap and the drive back to the pits separately. The tests do not measure the position error against a live player.

### Optional corner approach

A local Game Engine scene can contain up to eight measured braking zones per vehicle model. These zones are optional. If a model has no entry, this control does not change its pedal inputs. The pit exit and formation speed controls have priority.

Use the top-level `approaches` object in the scene. Use the decimal vehicle model ID as the key. Do not use a race number, pit number or grid slot. Supply one object or a list of one to eight objects. Put them in the direction of travel. The start of each subsequent zone must be after the end of the preceding zone. Leave a gap between zones. Each object has these fields.

| Field | Value |
| --- | --- |
| `version` | 1 |
| `start`, `end` | Increasing track fractions in the range 0 to 1. The span must be 0.01 to 0.08. Do not cross the finish line. |
| `entryKmh` | Entry threshold from 120 to 340 km/h. Do not exceed the first reference speed. |
| `marginKmh` | Speed margin from 0 to 5 km/h below the reference. |
| `samplesKmh` | 31 speeds at equal distances, including both ends. Use 40 to 360 km/h. Adjacent speeds must differ by 25 km/h or less. The total decrease must be at least 30 km/h. |

Use measurements from valid laps in the same conditions. Update the scene hash in the local profile. Keep the measurements and the profile out of Git.

The control needs a crossing of the timing line and a current road sample. In a race, it also needs the green signal. If a car crosses the line in formation, the control can operate after green. The timing checks apply separately.

A car must exceed the entry threshold in the first tenth of the zone. The control can decrease throttle and increase brake demand. It cannot reduce the driver's brake demand. Steering, position and lap validation stay with the existing systems.

Check pit exit, traffic, a second timed lap and a full race with the same profile. A valid first lap alone does not establish that the car can complete a session.

### Optional distance control in a race

A local Game Engine scene can contain a top-level object named `trafficSpacing`. Omit the object to keep the distance control off. The control uses the other active cars in the same simulation. The game driver continues to respond to other network cars.

The profile compiler checks `trafficSpacing` with the same rules as the driver. If a section is invalid, the compiler identifies the circuit and stops before it writes the bundle.

| Field | Value |
| --- | --- |
| `version` | 1 |
| `lengthM` | Circuit length in metres, from 500 to 50000. |
| `windows` | One to eight sections in the direction of travel. Do not overlap the sections. |
| `start`, `end` in each section | Track fractions from 0 to 1. A section that repeats each lap must have a span from 0.01 to 0.08. Only `raceStart` can cross the finish line. |
| `mode` in each section | Use `raceStart` for one section at the start of the race. Use `braking` before a braking point. Use `closing` on a straight before a braking point to check the path and speed of the car ahead. Use `paired` on a straight to also give space to two cars that are side by side. Use `slowCorner` when the gap decreases too much during braking for a slow corner. Use `follow` for a small gap that continues behind the same car. Use `returnToLine` where a faster car can pass and return to the line. |

After green, a driver above 162 km/h can reduce the throttle to increase the distance to a car ahead. The control uses the speed difference and the time gap. In `braking` and `returnToLine` modes, the target is 0.23 seconds. The distance range is 1 m to less than 22 m. In `slowCorner` mode, the target is 0.46 seconds. The distance range is 1 m to less than 34 m. In `returnToLine` mode, the driver must be near the line. The car ahead must be faster and away from the line. A car close behind prevents a new reduction in this mode. The control does not apply the brakes or change the steering.

The optional `closing` mode uses the speed threshold, distance range and target time of `braking`. It can start a new throttle reduction only if all three conditions apply.

- The car behind is faster.
- The difference between the two lateral offsets is less than 1.9 m.
- At the current speeds, the gap will decrease to less than 5 m within 5 seconds.

The estimate uses the distance along the circuit. It does not predict steering or braking. If no car meets these conditions, the control gradually removes the throttle limit. Use this mode only on a straight. Check the results with different grids. This mode cannot prevent all contact.

The optional `follow` mode checks the nearest car that meets all the conditions below. Use this mode on the approach to a slow corner.

- The speed of the car behind is more than 162 km/h.
- The gap along the circuit is at least 1 m. At its current speed, the car behind can travel this distance in less than 0.23 seconds.
- The difference between the lateral offsets is less than 1.9 m.

The same car must meet these conditions for 200 consecutive steps in the same section (0.5 seconds at 400 Hz). Then the driver can reduce the throttle. The control uses the `slowCorner` target of 0.46 seconds for this car only. If the car ahead changes or no car meets the conditions, the count starts again and the control releases the limit gradually. A change to the active car list clears the count and the limit. Check at least two laps with different grid orders. A change in one corner can cause contact on the next lap.

The optional `paired` mode includes the `closing` control. It can also reduce the throttle before the five-second estimate indicates a risk. This additional control has a target gap of 0.30 seconds. It applies only when all the conditions below are true.

- The driver approaches a slower car less than 22 m ahead. The difference between their lateral offsets is less than 1.9 m.
- A second car moves faster than the slower car. Their lateral offsets differ by 2 to 6 m. The distance between them along the circuit is less than 5 m.
- Both cars are at least 5 m ahead of the driver. At the current speed of the driver, the time to reach each position is 0.34 seconds or less.

The driver uses the lower of the two throttle limits. Use this mode only on a straight above 162 km/h. Test the section with different grids before use.

For an optional section at the race start, put `raceStart` first in `windows`. Set `start` from 0.92 to 0.99 and `end` from 0.01 to 0.08. This section crosses the finish line. Keep the other sections between its end and its start. For example, the following section starts at 94% of the lap and ends at 5.5% of the next lap.

```json
{"mode": "raceStart", "start": 0.94, "end": 0.055}
```

Only active grid cars that go from formation to green can use this section. The car must be in the section at the first control update after green. If the car is outside the section, it cannot use it later in the race.

The control can decrease throttle above 72 km/h. The target gap is 0.34 seconds. The distance range is 1 m to less than 34 m. The control releases the throttle limit as the car leaves the section. The car cannot use the section again in the same race. A car that joins later cannot use it.

Check both the grid order and other start positions before you use a new section. Compare contacts, valid laps and finish times. Earlier versions of the program reject a profile with an unknown mode.

If the driver keeps the throttle open after a section, the remaining reduction decreases by 0.5 percentage points per step. If the driver closes the throttle outside the section, the limit clears. The next acceleration starts without this limit. At 400 steps per second, a full reduction clears in 0.5 seconds. Only a new section can increase the reduction. A pit departure, a roster change or the end of the race clears the limit immediately.

Use local measurements to select the sections. Update the scene hash in the local profile. Check the default grid and different qualifying orders. Compare contacts, completed laps and valid times separately. Keep the measurements and profile out of Git.

### Misano

For the Misano driving tests, set `ACC_BOT_TEST_GAME` and the process path as above. Set `ACC_BOT_TEST_SCENE` to your local scene file, `ACC_BOT_TEST_CHECKPOINT` to the numbered physics file for the moving field and `ACC_BOT_TEST_GARAGE` to your garage file. Run one command at a time.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test local_five -- --ignored --nocapture
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test local_stalled_pair -- --ignored --nocapture
```

For the opponent checks, also set `ACC_BOT_TEST_DATA` to the local data directory that contains `opponent-models`. The first test uses one set of drivers. The second test changes drivers after the speed check. Both tests use three local cars and simulated reports from an opponent. They check the driver view when an opponent joins and leaves. They do not open a network connection.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib --profile release-test external_driver_ -- --ignored --nocapture --test-threads 1
```

See [Test coverage](gp-profile.md#test-coverage) for the two-profile position check.

## Compare the starting slots in the Game Engine

During the start, save a copy of the local `status.json` file. Use a report with `phase` set to `driving`. The next report replaces this file. Record the game display and the server order at the same time.

Find the local race number in `raceFormation.cars`. Use `displayNumberByRaceNumber` to identify the car on the display.

| Field | Meaning |
| --- | --- |
| `welcomeType` | Start procedure in the server welcome for this connection. Zero is a procedure code. Check the formation length separately. |
| `welcomeShortFormation` | Formation length in the same welcome. The value is `true` for a short formation, `false` for a full formation and `null` for an unknown flag. Check the actual positions separately. |
| `assignedSlot` | Grid slot from the server that the driver holds in memory. |
| `placedSlot` | Slot that the simulator used to place the car. The first slot is 1. This value does not track the position of a moving car. |
| `greenMs` | Start signal time from a valid race schedule for this car. |
| `lapStartMs` | Current lap start on the local clock for a car with a placement. This value can change at the next crossing. |
| `firstRaceLap` | Local crossing times for the first race lap in the send queue. See the procedure below. |
| `serverOrder.latest` | Last complete race table that included this car. The report keeps only the values below. |
| `serverOrder.beforeGreen` | Last available observation with a poll time before the scheduled start. |
| `serverOrder.firstOneLapGapBeforeGreen` | First observation before green in which this car had exactly one lap less than the leader. The report omits this field if no such observation is available. |

A null value means that the field is unavailable. The two slots can differ during a grid change. Compare successive reports. Use `raceFormation.clockMs` for the simulation time in milliseconds. The local lap start can occur before the start signal. The server supplies the official lap count.

### Check a gap of one lap during formation

The first race table can arrive after the grid but before the race clock. If the grid includes the local car, the driver keeps recent observations and the first gap of one lap. The report shows these observations only after the clock confirms the race. A replacement grid, a result message, a reset or a clock for another session cancels the pending observations.

1. Save the report and a picture of the game display at the same time. Check the race number.
2. Read `serverOrder.latest`. The application uses the server car ID to find the row. `position` is the row number, starting at 1. Compare `laps` for this car with `leaderLaps` for the first row in the same table.
3. Check `pollMs`. This is the local network clock in milliseconds at the start of the poll that read the last byte of the table. It is a 32-bit clock. It does not give the time when the server sent the table. The server can omit a table if the order and the other values did not change.
4. After green, check `serverOrder.beforeGreen`. If the start time arrives late or changes, the application checks the last eight different poll times for this car. For each time it keeps the last row. A poll at `greenMs` does not qualify. Later polls do not remove a confirmed row while it remains before green. If the schedule changes, an older row can be unavailable.
5. Check `serverOrder.firstOneLapGapBeforeGreen`. A later table can show equal lap counts. Compare the poll times and the time of the picture. Two tables can have the same poll time. The first observation does not tell you how long the difference lasted.
6. If the field is absent, check the schedule and the server log. The application can only check tables that it received.

The application starts to read tables after it receives a race schedule. It ignores incomplete tables, tables with duplicate car IDs and tables without this car. A null observation means that no sample is available. A session reset clears all observations. These values have no effect on the grid, the controls or the timing reports.

### Check the first race lap

1. Save a report during the race, after the first lap. The application clears the data when the session resets.
2. Read `firstRaceLap` for each car. This field is null until the application puts the first sector in the send queue. A new first sector replaces an incomplete lap. A completed first lap stays in the report even if the time is invalid for a best lap.
3. Compare `startMs` with `greenMs`. The application uses the local lap start that was available at the first sector. If the start is null, do not estimate it from the sector time.
4. Compare `sectorOneMs`, `sectorTwoMs` and `finishMs` with the server log for the same car. These values are crossing times in milliseconds on the simulation clock. Subtract consecutive crossing times to get durations.
5. Check the first lap in the server results. A time in the local send queue does not confirm that the server received it.

### Check an interruption of the lap clock

Read `lapTimingDiagnostics.cars` for the same local race number. The Game Engine uses `firstClockReset` to keep the first interruption for each car until its timing system resets. The field is null if the clock did not discard a lap in progress. A track limit violation alone does not discard the lap.

- Compare `startMs` with the start of the lap under investigation. `sectors` is the number of local sector crossings since that start.
- Read `cause`. The clock checks for an invalid sample, a time interval outside the limits, a large change in position, a backward crossing or an unexpected timing line.
- Compare `previousMs` and `currentMs` with the simulation clock. Compare `previousFraction` and `currentFraction` with the positions on the circuit. A nonfinite value is null.

The circuit position can stay constant while the car moves backwards. After a small reverse step, the Game Engine can keep the clock if the position stays constant for 100 to 500 ms. The check requires a sample every 10 ms, continuous body movement and four loaded tyres on the road.

The decrease in circuit position must not exceed 3.1 m or the measured horizontal displacement. If the reading stays constant for more than 300 ms, the total distance that the body travels must also be 3.1 m or less. This distance includes the step when the reading decreases. A backward crossing of a timing line still stops the clock. The check cannot add a sector or change an invalid lap to a valid lap.

The record identifies the check that stopped the clock. It does not identify the cause of a change in vehicle position. Do not combine sector times from different attempts.

## Check before you claim support

- [ ] Check the [profile inputs](gp-profile.md#required-local-data) and file hashes. The loader also needs surface properties, racing line and pit route metadata, a pit search grid, braking factors, environment values and vehicle model records. Leave the layout unverified if an input has no independent source.
- [ ] Restart the app. Run the offline check with 24 drivers. Check every pit and grid position for wheel contact and clearance.
- [ ] Test pit departure, a timed lap, formation, race start, a full race lap and pit return. Verify that the three sector times add up to the lap time. Record which tests passed. Report server tests separately.
