# Offline vehicle experiments

This standalone Rust crate uses the standard library. It opens no game process, loads no game modules and makes no network connections. It uses generated controls, local CSV files or supported MoTeC LD recordings. The [Windows preview](../README.md) still uses its existing driver for live sessions.

The model advances a generic rear-wheel-drive GT car on dry pavement at 400 Hz. It estimates front and rear tire forces, longitudinal load transfer, drag, downforce and yaw. The six-speed automatic transmission interrupts drive torque during shifts. The default vehicle starts at rest with its engine at idle. The model has no reverse gear, individual wheel suspension or racing strategy.

See the [model equations and calibration](../docs/vehicle-model.md) for the units and assumptions.

## Try it without a game installation

Run these commands in this directory with stable Rust. Use a fresh output directory. Existing files are never overwritten.

```powershell
cargo test --release --offline --locked --all-targets
cargo build --release --offline --locked
$sim = ".\target\release\server-bots-sim.exe"
$out = Join-Path $env:TEMP ([guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $out | Out-Null
& $sim simulate slalom "$out\reference.csv"
& $sim replay "$out\reference.csv" "$out\rerun.csv"
& $sim compare "$out\reference.csv" "$out\rerun.csv"
& $sim bench 24
& $sim grid-test
& $sim formation-test
& $sim pit-test
& $sim lap-test
& $sim session-test
& $sim roster-test
& $sim worker-test
& $sim pass-test
& $sim race-test
& $sim circuit-test
& $sim impact-test
& $sim wall-test
& $sim crossing-test
```

`straight` and `slalom` each generate 16 seconds of inputs. The first accelerates, coasts and brakes. The second adds steering reversals. Repeating a generated input trace with the same build should produce zero error. This establishes repeatability only.

`bench` times 60 simulated seconds of independent vehicle steps for 1–24 cars. It counts field updates that exceed the 2.5 ms budget. The timings exclude contacts, rendering, communication and driver decisions.

For a standalone Windows x64 CLI, run `.\Build-Standalone.ps1 -OutputPath "$out\server-bots-sim.exe"` from this directory with PowerShell 7 and the MSVC Rust toolchain. The script runs the tests and links the C runtime statically. This file contains only the offline commands. It cannot join a server.

## Check lap times

Run `server-bots-sim.exe session-test` to check a complete offline drive from the pit boxes through two timed laps. Three cars share one road. The engine in slot 10 starts after a stall. The car in slot 3 takes a shortcut on its second lap. The test compares two runs with different input orders. The results for each slot must stay the same.

Run `server-bots-sim.exe lap-test` to drive three laps on a synthetic circuit. The command needs no input files. It prints all sector times, the elapsed time and validity for each lap. The second lap must be slower than the first lap. A shortcut must invalidate the faster third lap. Only a valid lap can set the best time.

See [offline timing](../docs/offline-timing.md) for the reversal tests, road limits and optional checks on local routes.

## Change the cars during a session

Run `server-bots-sim.exe roster-test` to remove car 10 on its second lap. Slots 3 and 24 stay on the circuit. After one second, a new car starts in box 10 with a stalled engine. It must restart and complete a valid lap. The test compares two slot orders, all four wheel angles and a separate lap clock for each drive.

Use [Session](src/session.rs) to change the field between simulation steps. Read [the entry and departure rules](../docs/offline-timing.md#change-the-active-cars) before you reuse a slot. This command uses a synthetic road and no server.

## Check the field clock

Run `server-bots-sim.exe worker-test` for a one-minute simulation. The test uses 24 cars on a synthetic circuit. It holds the cars for three seconds. It then runs six seconds of formation and gives the green signal. Each car must accelerate, brake, turn and complete one valid lap.

The test supplies time to the [clock](src/pacer.rs). It simulates pauses of 242.5 ms, 500 ms, 2 s and 30 s between calls. The last pause includes all 24 lap finishes. The first step in this pause starts 29.9975 s late. Each call runs up to 64 steps. The caller repeats the call until all steps are complete. The clock keeps the original 2.5 ms step.

The test compares all 576,000 motion and timing samples with a second field that advances one step at a time. Both fields use the same vehicle model. This comparison checks the clock. A model error can affect both fields in the same way.

Run `server-bots-sim.exe worker-test --realtime` to measure one field on this computer. Allow at least one minute. This test uses a monotonic clock. It does not insert delays. It reports three different times.

- The start delay measures the interval from the planned start to the actual start of a step.
- The step time includes the simulation, the lap clocks and the checks for all cars.
- The finish delay includes both the start delay and the step time. A value above 2.5 ms means that the next step was due before this step finished.

These measurements depend on the computer and its workload. A long pause can delay every car. The offline test checks that the simulation keeps all steps. It cannot confirm delivery to a live server.

## Check a pass

Run `server-bots-sim.exe pass-test`. A faster car starts 45 m behind a car with a speed target of 22 m/s. The driver must change lanes, pass the other car and return. The test measures the smallest gap between the sides of the cars while their lengths overlap. It checks the motion of all four wheels at every step.

The test repeats the drive on both sides of the road. It also reverses the input order. Each slot must keep the same steering, throttle, brake and motion samples. See [passing on a straight](../docs/offline-driver.md#pass-on-a-straight) for the limits.

## View the race

[Build the Windows viewer](../BUILDING.md#build-the-offline-race) to watch the [oval race](#check-the-race-results) or a [closed circuit race](#run-a-race-on-a-closed-circuit). See the [playback controls](../README.md#offline-race). Both built-in circuits run without a recording or game installation.

The [race library](src/race.rs) sends the grid at tick zero and one frame every 16 steps. At 400 Hz, this gives 25 regular frames per simulated second. The viewer also gets the exact steps for green, the oval pass and the last finish. Each step appears only once. Playback speed does not change the physics or lap times. The oval has a limit of 240 simulated seconds. The limit for other circuits depends on the lap length and the position of the timing line.

## Check the race results

Run `server-bots-sim.exe race-test`. The same 24 cars stay on the synthetic circuit from the grid to the last finish. They wait three seconds and complete one formation lap. During the last 100 m before the signal, each car must stay between 69.8 and 70 km/h. The signal changes to green when the pole car returns to the line.

The timing line is 100 m after the signal. The next crossing of this line starts the first race lap for each car. The test excludes the formation lap. Each car must complete two consecutive valid race laps. The leaders continue until the last car finishes.

The table gives the position, grid slot, time from green, gap to the winner and both lap times in milliseconds. The time from green includes the approach to the timing line. The order uses the finish time on the common clock. If two cars finish in the same millisecond, the lower slot comes first.

Slot 21 has a speed target of 29 m/s after green. Slot 23 starts in the next row in the same lane. It must pass slot 21, return to its original lane and finish ahead. The test checks the change of order from the measured positions on the circuit.

The test repeats the race with the input order reversed. The starting positions stay the same. A pause of 750 ms between clock calls includes the last finish. Both runs must give the same lap times, sectors, order, gaps, pass and return times, and last step.

## Run a race on a closed circuit

The [standalone driver](../docs/assigned-driver.md#run-more-laps) can continue after the two timed laps in the viewer. Each car uses a local position on its lane to steer and brake. The driver keeps a separate count of the circuit lengths it has covered. It uses the total distance to keep the formation and to finish a pass. The road data stays the same size as the cars complete more laps.

Run `cargo test --release --locked --test endurance` from the simulator folder to check 12 timed laps on both lanes and six formation laps on a slope. Run `cargo test --release --locked --lib race::wrap_pass` to check a pass across the fourth circuit boundary.

Run `server-bots-sim.exe circuit-test` to drive through left and right turns on a [2.03 km test circuit](src/mixed_course.rs). The 24 cars have the same speed limits. Each driver uses the road shape and nearby traffic to select a speed. A pass is optional. The test runs twice. It reverses the input order for the second run and compares the sector times, finishing order and range of approach speeds.

To use your own [position file](#positions-only), select a point on a straight. Give the horizontal distance in metres from the start of the file to this point. For example, use this command for a point at 640 m.

```powershell
& $sim race-route "positions.csv" 640
```

The file must contain two forward crossings of the same line. Include 10 m before the first crossing and 10 m after the second. The two paths must stay within 2 m of each other in this section. The [reader](src/race/recorded.rs) checks the direction at 1 m intervals and joins the paths over these 20 m. Supply one lap of 500 m to 30 km between the crossings. Keep your file outside the repository.

The simulator uses the horizontal path as the centre of a road 10 m wide. It selects a start on the straightest 330 m section. The timing line is 100 m after green. Sector lines are at one third and two thirds of the lap distance from green. These are local test lines. The simulator does not use the recorded speed, lap times, pit lane or official track limits.

The [road profile](src/elevation.rs) uses `y_m` as height. Vertical movement of the recorded car can include suspension travel. A triangular filter covers about 24 m to reduce this effect. The two passes must agree within 0.5 m in height at the overlap checks. The reader rejects a vertical jump above 0.30 m per tick or a filtered slope above 20% in either direction. For a flat comparison, make a separate file with the same X and Z positions. Set every `y_m` to zero.

The command reports the height range and the minimum and maximum grade at 1 m intervals. The viewer shows the grade and height for the selected car. Height is zero at the green signal. Positive grade means uphill. See the [vehicle model](../docs/vehicle-model.md#road-grade) for the force calculation and its limits.

The command runs one race and prints the approach speeds and results. The cars must stay on the road and avoid contact. The run stops if a car cannot hold 69.8 to 70 km/h in the last 100 m before green. Use a course with a long, nearly straight approach. The [closed circuit tests](tests/closed_course.rs) calculate the sector times again from the display positions. Use **Local CSV** in the viewer to see the same race. The green marker shows the end of formation. The white marker shows the timing line.

## Check a race grid

Run `server-bots-sim.exe grid-test` to compare two starts with the same 24 slots in different orders. Each start lasts 60 seconds of simulation time. The grid has two columns on a level straight. This test needs no input files.

The [grid check](src/scene.rs) accepts one to 24 stationary vehicles. Give each vehicle a unique slot from 1 to 24. Use the same coordinates for all cars and the road. All four wheel centres must be on the road. A wheel in the pit lane or an overlap between car bodies prevents the start. The check keeps the assigned positions and headings.

Use `MotionSink::current()` to inspect the initial poses at tick zero. Use `Sample::wheel_centers()` to get the four wheel positions in metres. The flat test road has a height of zero metres. The [placement tests](tests/flat_scene.rs) compare two starts and the first motion step. The road check applies only at the start. The [lap clock](../docs/offline-timing.md) uses its own rule during the lap.

The cars must stay in their assigned positions for three seconds. They must then start together and reach 69.8 to 70 km/h within five seconds. They must stay in that range for the rest of the test. The speed limit is 70 km/h from the first tick.

The [test](src/grid_test.rs) compares each sample by slot. It checks the position, speed, heading and wheel travel. A difference between the runs or contact between cars causes an error. A [separate test](tests/grid_stall.rs) stalls one engine to check that only the correct slot shows a delay.

The test uses local slot assignments. It does not check a connection to a server or a formation lap through corners.

## Drive a formation lap

Run `server-bots-sim.exe formation-test`. The command needs no input files. It runs one lap with left turns and one with right turns. The second run reverses the input order. Each run uses a flat test circuit with two 600 m straights and two turns of radius 60 m.

All 24 cars must hold their grid positions for three seconds. The cars then drive in two columns. The limit is 70 km/h until the pole car crosses the line. On the last 100 m of the approach, all cars must stay between 69.8 and 70 km/h without braking. The test reports the speed of the last row and the distance between slots 22 and 24.

At green, each [circuit driver](../docs/offline-driver.md#transfer-control-at-green) takes control of the same car. All cars must accelerate on the first step and cross the line within five seconds. The test rejects contact or a break in wheel motion. The signal comes from the test. This command does not check live start rules.

## Check crossing traffic

Run `server-bots-sim.exe crossing-test`. Two drivers approach a crossing on perpendicular straights. They start 300 m from the crossing at the same speed. The command runs the test at 20 and 50 m/s. It reverses the car order for each speed.

The car from the right must cross first. Both cars must keep moving and clear the crossing without contact. The output gives the crossing times and the minimum gap between the bodies. The [driver guide](../docs/offline-driver.md#check-crossing-traffic) gives the limits of this check.

## Check simultaneous impacts

Run `server-bots-sim.exe impact-test`. In the first test, two cars approach a stationary car from opposite directions at 20 m/s. In the second test, one car hits a stationary car that touches a wall. The stationary car must stay in place in both tests.

The command checks all input orders in four positions and orientations. It checks the rebound speed, energy and contact reports. It shows the highest speed of the middle car and the largest remaining overlap. Each must be less than 0.0000001 in the indicated unit. See the [vehicle model](../docs/vehicle-model.md#vehicle-contact) for the limits.

## Check wall contact during a restart

Run `server-bots-sim.exe wall-test`. The command runs two offline sessions in one process. Each session has 24 cars. The car in slot 1 presses against a wall for 60 seconds. Every step must report exactly one contact with that wall. The test compares the other 23 cars with cars that drive alone.

The first session ends with the car against the wall. The test creates a new field and a new motion recorder. It reverses the input order and checks each slot at tick zero. In the second session the driver applies no throttle on the first and last steps. Neither step can report a contact.

The output gives the setup time, the first step time and the time for 24,000 steps under pressure in each session. The step times include vehicle motion, contact and motion samples. They exclude the comparison with the reference cars. The test counts steps that take more than 2.5 ms. The count depends on the computer. A slow step alone does not cause a failure.

## Test the vehicle field

Run `server-bots-sim.exe pit-test` for the [24-car departure test](../docs/offline-driver.md#release-a-field). It needs no input files. It checks the order of departures, two engine starts, motion samples, the 60 km/h pit limit and the exit order. It returns an error if the cars touch.

This test reports the time for driver decisions, vehicle motion, contact checks and sample collection. It excludes the checks on the output. A slow step increases the count of steps over 2.5 ms. It does not stop the test.

Run the three field tests from this directory.

```powershell
cargo run --release --locked --offline --example field_test
```

Each test uses 24 vehicles for 60 simulated seconds. The first test uses two columns at a target speed of 70 km/h. The second test holds each vehicle against a separate wall. The third test uses an external list of grid slots. The vehicles must stay in their assigned positions for three seconds before release.

Each vehicle uses the slot that the caller assigns to it. For example, `[3, 15, 24]` puts three vehicles in those slots and leaves the other slots open. The grid is on a straight test surface. This test does not check a server, a circuit or an actual race start.

## Drive a route without recorded speed

Run the public [pit departure tests](tests/pit_departure.rs) and [circuit test](tests/circuit.rs) with synthetic routes.

```powershell
cargo test --release --offline --locked --test pit_departure --test circuit
```

To test your own route, use a [position file](#positions-only) that starts in a pit box. Set the merge distance and the end of the pit lane in metres from the start of the route. These example distances are test inputs.

```powershell
& $sim drive-route $env:ACC_BOT_REFERENCE_OUT 18 300
```

The command drives one car. It reports elapsed simulation time, maximum distance from the path and peak speeds. It stops at the end of the route. The time includes the pit departure. It is not a lap time.

The [driver](src/driver.rs) uses the horizontal route shape. It ignores vertical motion and recorded pace. The merge must be 10 to 20 m from the start. The pit lane must end after the merge. The maximum route length is 100 km. A horizontal jump above 0.30 m per tick stops the test.

See [driver checks and limits](../docs/offline-driver.md) for the traffic model, starter and optional lap tests.

## Compare the model with measurements

### Recorded driver inputs

Use [the recording procedure](../docs/recorded-inputs.md) for a supported MoTeC LD recording. The `measure` command applies the recorded throttle, brake and steering inputs. It checks speed, rpm, gear, lateral acceleration and yaw rate at the original sample times. Use a separate run for optional gear and shift calibration. For a pit exit, you can specify the [limiter release frame](../docs/recorded-inputs.md#check-a-pit-exit). Use the `compare_runs` example to compare multiple drives. Keep all recordings private.

### Same inputs

`replay` applies the recorded throttle, brake and steering to a new vehicle at rest, facing +X with +Y to the left. It ignores the recorded vehicle states after validating the file. `compare` requires the same sample count and exactly matching controls at each tick. It reports RMS and maximum errors in position, speed, wrapped heading, yaw rate and engine speed, plus the number of gear mismatches.

```text
tick,throttle,brake,steer,x_m,y_m,yaw_rad,speed_mps,yaw_rate_rps,rpm,gear
```

Tick 0 is the **result of the first step**. Use consecutive integer ticks at 400 Hz, pedals in [0, 1] and steering in [-1, 1] with positive values turning left. Match the vehicle origin, initial state and units before comparing. The current Misano recordings lack these controls.

### Positions only

These files start at the **initial position** at tick 0. The vertical axis is Y. Each subsequent tick advances 1/400 second.

```text
tick,x_m,y_m,z_m
```

Use a recording from the [optional local test](../BUILDING.md#optional-private-reference-recording) or a synthetic trajectory. Creating a Misano recording uses the licensed Windows installation. Analysis runs independently. Keep measurements and plots private.

```powershell
$file = $env:ACC_BOT_REFERENCE_OUT
& $sim trajectory $file
& $sim follow-speed $file
& $sim follow-path $file
cargo run --release --locked --offline --example segments -- $file
cargo run --release --locked --offline --example envelope -- $file
cargo run --release --locked --offline --example plot -- $file "$file.private.svg"
```

- **Trajectory** measures accumulated 3D distance, displacement and speeds over trailing 100 ms windows. Vibration, jumps and backward movement contribute to the distance.
- **Follow-speed** uses throttle and brake on a straight line to follow the measured 3D speed. It cannot test direction or cornering.
- **Follow-path** projects the recorded line onto X/Z and estimates initial heading from the first metre of displacement. The controller looks ahead along the known geometry. It uses recent speed and current progress to choose throttle and brake. Only pedal and steering inputs move the simulated vehicle. The test uses no recorded vehicle state to reset it.
- **Segments** locates the largest position error in each ten-second interval. **Envelope** estimates acceleration from positions. **Plot** writes a standalone SVG with the paths, speed and time-matched error.

Both controllers expect a near-stationary launch. They reject an initial 100 ms average over 1 m/s and jumps over 0.30 m per tick. A stationary first window alone cannot establish that every initial condition matches.

The same-time error compares horizontal coordinates at the same tick. Distance to the local path uses the nearest point on nearby finite segments, including their ends. A car can stay on the line while falling behind. The two metrics expose that difference. The reference supplies a route and target pace, so this experiment cannot establish agreement with the game's driver or physics under identical inputs.

## Model calibration

The model uses dry-grip estimates of 1.55 for the front axle and 1.70 for the rear axle. Several combinations of grip and downforce can describe the observed accelerations. For `follow-path`, the controller looks ahead by 3 m plus 0.65 seconds of travel at the current speed. The [circuit driver](../docs/offline-driver.md#set-speed-from-geometry) reduces that time to 0.55 seconds at speed. These settings need independent checks at other speeds and on other surfaces.
