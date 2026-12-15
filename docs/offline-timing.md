# Offline lap timing

The [Rust simulator](../simulator/README.md) checks local timing lines in the horizontal plane. On a recorded circuit the road grade changes vehicle forces. It does not change the timing geometry. The live driver uses its own timing system. The simulator sends no times to a server.

## Run the test

Run these commands from the `simulator` directory.

```powershell
cargo run --release --locked --offline -- lap-test
cargo run --release --locked --offline -- session-test
cargo test --release --locked --offline --test lap_clock
```

In the [circuit test](../simulator/src/lap_test.rs), one car drives three consecutive laps. The driver uses half throttle or less on lap 2. On lap 3, the driver turns 120 m early. The car crosses the infield and returns to the road before the first sector line. The timing lines and road remain in the same positions. The clock must keep lap 1 as the best valid lap.

The [clock tests](../simulator/tests/lap_clock.rs) use known positions and times. They check short reversals, missed lines, cuts, pit entry, repeated samples and two cars with different results.

## Set the road limits

Give [Road](../simulator/src/road.rs) a centre line and a half-width in metres. Repeat the first point at the end to close the road. Each segment has round ends. An optional pit lane has its own centre line and half-width.

The test uses the four wheel centres from the [motion model](offline-driver.md#check-motion-in-memory). It makes the following checks on each tick.

1. If any wheel centre is in the pit lane, mark the sample as a pit visit.
2. Otherwise, if at least two wheel centres are on the road, accept the sample.
3. If fewer than two wheel centres are on the road, mark the sample as a cut.

The road has no elevation or wheel loads. At an intersection, a wheel can use either branch. This test cannot distinguish a bridge from the road below it. The road width and timing lines are test inputs.

## Measure a lap

Use one [LapClock](../simulator/src/timing.rs) per slot. Supply the start and finish line first. Then supply the ends of sectors 1 and 2 in driving order. Each line has a centre, half-width and forward direction. Keep all lines separate by more than one step of travel at 120 m/s. The constructor checks separation along the local axes of each pair.

Send the motion sample and road result together at 400 Hz. The first sample sets the initial position. Each subsequent tick must increase by one. A wrong slot, missing tick or position jump above 0.30 m causes an error. A rejected sample leaves the clock unchanged.

The clock measures the forward crossing of the vehicle centre within the width of each line. It interpolates the crossing between consecutive positions. It rounds each crossing time to the nearest millisecond. For a half millisecond, it selects the even integer. It treats values within one picosecond of the midpoint as a tie. This tolerance limits the effect of rounding errors when the line is at an angle.

The differences between the crossing times give the three sector times. Their sum equals the elapsed time.

The first forward crossing of the start line starts the clock. If the car reverses across the last line and returns over it, the clock keeps the first time. A missing or out-of-order sector cannot produce a completed lap. The next forward start can begin a new lap.

The first cut or pit visit invalidates the lap. Both samples around a finish crossing apply to the two adjacent laps. Each complete lap updates the last result. Only a faster valid lap updates the best result.

## Time a field

Use [FieldTiming](../simulator/src/timing.rs) with one to 24 unique slots. Give it a shared road and three timing lines. Use the same slot order as the motion recorder for the entire run.

Submit all samples for tick 1 together. Increase the tick by one for each complete field. A successful call returns the motion and road result for each car. It also returns a lap for each car that completed one on this tick. Use the assigned slot number to read a clock.

If a sample fails, no clock advances. Correct the samples and submit the complete field again for the same tick. Do not advance the vehicles a second time.

The [session test](../simulator/src/session_test.rs) starts the cars in slots 3, 10 and 24. It repeats the run with the same slots in a different input order. It checks the pit speed, engine restart, contact, lap times and best valid laps. These are fixed assignments for one simulated session. The test does not model a change of session or a network connection.

## Change the active cars

Use [Session](../simulator/src/session.rs) for a field that can change. Supply a road with a pit lane, three gates, the walls, a minimum interval between departures in ticks and zero to 24 assignments. Each slot from 1 to 24 can have one active car.

1. Call `join(assignment)` between steps. Supply the assigned box at the start of the route. All four wheel centres must be in the pit lane. A car cannot overlap another car or a wall. The controller also checks the planned stopping distance of cars that have left their boxes. This check assumes that each car follows its route.
2. Call `step(true)` to permit a departure or `step(false)` to hold the waiting cars. The session returns a complete set of timed samples in order of entry. Look up each car by slot. The index can change. Each successful step adds one tick, even when there are no cars.
3. Read the last lap and best lap before you call `remove(slot)`. Removal discards the active clock for that occupant. Keep a separate copy of the results if you need them later.
4. A new occupant starts at rest with zero wheel rotation and no previous times. The entry pose has the current session tick. The first step after entry sets the baseline for that lap clock. The other cars keep their motion and clocks.

The lowest waiting slot with a clear exit has priority. A car keeps priority while its engine starts if its exit stays clear. If a new lower slot is blocked, another car can leave first. The minimum interval still applies if the last car leaves the session. The existing [fixed field](offline-driver.md#release-a-field) keeps strict slot order.

A rejected entry or removal does not change the active cars or their results. A failed step or a contact stops the experiment. Discard that run. Start a new session to repeat the test.

## Check three local routes

Use the [private recordings](offline-driver.md#repeat-the-tests) for cars 26, 76 and 93. Keep the files outside the repository. Run the following command from the `simulator` directory.

```powershell
cargo test --release --locked --offline --test laps_private -- --ignored --nocapture
```

The [test](../simulator/tests/laps_private.rs) sets the same road and lines for all three drives. The reference road follows the route of car 26 from 620 to 4820 m. The road half-width is 3 m. The lines at 640, 2100 and 3400 m have a half-width of 2 m.

Each driver selects its own pace. A separate calculation checks all four crossing times from the simulated positions. The test also measures the interval between the same lines in the original recordings. This comparison measures pace. It does not certify the lap times or the limits of the actual circuit.
