# Offline pit departure and circuit tests

The [Rust simulator](../simulator/README.md#drive-a-route-without-recorded-speed) runs these tests without a game or a network connection. The Windows launcher uses the same simulator for **Offline race** and **Native Engine**. Only a server session opens a game connection.

## Assign a route

1. Select a route that starts at the centre of the assigned pit box. Use the same ground coordinates for all cars and walls.
2. Set the merge distance and the end of the pit lane. Measure both along the path.
3. Use `Route::vehicle` to put the car at rest in the box. The first metre of the route sets its heading.
4. Give each car its own `Driver`. Keep the same car index for the entire test.
5. Call `Driver::controls` for each car from the same field state. Pass the commands to `Field::step` once per tick. Stop the test if either call returns an error.

Only the [vehicle model](vehicle-model.md) moves the car after placement. The driver sets the throttle, brake and steering. It provides no reverse gear or recovery after a collision.

## Drive in two columns

Use [RollingField](../simulator/src/rolling.rs) for a start on a flat course. Supply the slots in vehicle order, the centre line, the pole distance and the road. Start the line far enough behind the pole to include the last row. Slot 24 needs 99 m. Keep any empty slots. The road check applies to the initial grid.

1. Use `Phase::Hold` to keep the brakes on.
2. Use `Phase::Formation` to start the cars. They follow lanes 1.75 m to each side of the centre line. The driver looks ahead 2.5 m plus the distance it can travel in 0.30 seconds. The shorter distance helps the car change direction in a tight turn.
3. Send `Phase::Green` when the start signal changes. Continue to use this phase on each step. The drivers use the distance on their own lane for the transfer.

The controller measures row spacing along the centre line. It subtracts the effect of each row's starting position. The car furthest behind its assigned position sets the reference. Cars ahead of that reference reduce speed. The controller never moves a car to correct the gap. A wrong phase request leaves the field unchanged. Stop the run after a simulation error. The last complete set of samples stays available.

## Pass on a straight

Use [PassingField](../simulator/src/rolling/passing.rs) to let cars change lanes after green. Give it the same slots, centre line, pole distance and road as a rolling field. Also give it a list of optional speed targets by slot. Each target must be between 20 and 65 m/s. A slot without a target uses 65 m/s. Braking for traffic and bends still has priority.

The planner checks traffic ten times per second. The driver continues to control the car at 400 Hz. The car must gain at least 1 m/s on the leader or follow it at a steady pace. Its speed target must exceed the measured speed of the leader by at least 8 m/s.

1. Check the straight ahead and both lanes. Keep space for the approach, the move back and braking. If there is a leader in each lane, allow space for both following distances at the speed of the leader in the original lane. Reserve more space if a car approaches from behind. If several cars can pass, use the shortest estimated time to reach the leader. Use the lower slot to resolve a tie.
2. Connect the lanes with a smooth curve. The driver steers along that curve. Keep the original vehicle, wheel angles and lap clock. The controller checks all four wheels against the road and pit limits on each step.
3. Use the other lane until there is space to return. Keep at least 12 m between the vehicle centres along the road. Increase the gap at speed so the following driver can maintain its pace. If the speed advantage stays at or below 0.1 m/s for ten checks, the car can also return behind its rival. Check traffic and the road again before either return.

Only one driver in a field can change lanes at a time. The reservation stays active until that car returns. Both changes around a local rival need a straight. The cars can travel side by side through a bend. Traffic can prevent a return or delay the next pass. The planner estimates future motion from current speeds. It cannot guarantee a gap if another car changes speed or direction. Contact between local cars or a wheel outside the circuit stops the test.

Use `AssignedField::step_with_numbered_traffic` to supply a stable race number for each [observed car](assigned-driver.md#observe-other-cars). The driver can pass a moving car with a number. It also checks gentle bends for space. It uses points at the same distance along the road to move from one lane to the other. It checks the road every 2 m. The heading must stay within 0.10 rad of the initial direction. The change over 10 m must not exceed 0.02 rad. The [bend test](../simulator/tests/pass_bend.rs) checks both lanes. Cars without numbers can cause braking or prevent a lane change.

Run `server-bots-sim.exe pass-test` for two straight passes in both input orders. Run `server-bots-sim.exe race-test` for a pass in a 24-car race. These commands use synthetic roads.

## Transfer control at green

For a [closed circuit](../simulator/README.md#run-a-race-on-a-closed-circuit), use `ClosedCourse::new` with one lap in the direction of travel. Repeat the first point at the end. This point sets the green signal. Specify three distances from green in metres for the timing line and the next two sector lines. Each line must cross the path only once.

When the pole car is within 120 m of green, the driver permits a position difference of up to 0.25 m along the road before it reduces speed to align the rows. This prevents small steering corrections on a slight bend from slowing one column. The speed limit stays at 70 km/h.

Use `CircuitLine::new` for a lane with no pit section. Include the full distance for all planned laps and enough road after the finish. Use one line per lane. The drivers in that lane share the geometry and speed plan.

Give `Driver::rolling` the line, the distance along that line and the current vehicle. Include the distance of any previous lap. The function checks the heading, position and forward motion. It keeps the vehicle state. The first call to `controls` can then use the current field. The pit release signal has no effect on a rolling driver.

On the circuit the driver measures the gap along the path to the car ahead. It limits the closing speed. At a steady pace, it allows 0.12 seconds of travel in addition to the 6 m stop gap. The contribution from the speed of the car ahead has a limit of 70 km/h. Above this limit, the required gap increases faster. A separate braking calculation can reduce the requested speed further. A stationary car still requires a stop.

The [rolling tests](../simulator/tests/rolling.rs) check the last row at green and a sudden stop in both columns. These tests use a level straight with equal cars. They do not verify a live race start.

## Check crossing traffic

The crossing check applies to a car aligned with a straight that continues for at least 12 m beyond the crossing. The driver checks traffic that moves across the road at nearly a right angle. It estimates when the other car will enter and leave its path. The calculation includes the size of both cars and a margin of 0.75 m. It assumes that the other car keeps its velocity. Outside these conditions the driver uses the usual check for a car ahead.

The driver checks up to 3.25 seconds ahead for traffic from the right and 2.5 seconds for traffic from the left. This difference helps two equal cars decide who goes first. The driver checks whether its current speed is sufficient to clear the crossing before the other car arrives. If there is room to stop, it can wait even when acceleration would let it cross first.

On a short approach, braking can put the car in the path of the other vehicle. When the stopping distance is in doubt, the driver tests braking and acceleration on copies of the vehicle. The test compares both bodies at each step for up to 12 seconds. If braking would cause contact and acceleration could clear the crossing, the driver keeps its normal speed plan. Speed limits and other traffic still apply. They can prevent the predicted acceleration.

If both trials predict contact, the driver compares arrival times at the intersection. The driver brakes if it will arrive at the same time or later. An earlier car uses the usual check for a car ahead. The other driver can also brake. The tests include a case where both drivers change speed at close range. This check cannot prevent all collisions.

If both cars stop just short of the crossing, the car on the right can move first. The driver needs more than 1 cm of clearance to pass the nose of the stationary car on the left. The target speed for this movement is 2 m/s. Both cars use the same angle and margin limits when they stop and when they start. The driver measures the 12 m of straight road from the intersection of the centre lines.

The other driver waits until the path is clear. It can wait indefinitely if the car on the right stays within the margin. If neither car has room to pass, both can remain at rest. The driver cannot reverse. A driver that must steer back to the line cannot use the restart rule.

The [tests](../simulator/tests/crossing.rs) use level roads and straight paths. They include a car that continues at a fixed speed. The prediction does not cover a sudden turn or a stop in the crossing. A car can start too close to clear the crossing or stop in time. The driver cannot steer around an obstacle. The normal check for a stationary car still applies.

## Release a car

Give one waiting car at a time permission to leave a shared lane of boxes. Keep the permission until departure. The caller must prevent conflicting departures from adjacent boxes.

The [release check](../simulator/src/traffic.rs) reserves a straight lane from 18 m before the merge to 3 m after it. The lane extends 1.75 m to each side. The check includes the dimensions of each other car. It projects traffic along its current direction of travel for five seconds plus one second of reserve. It allows for acceleration of 5 m/s². If the full car stays outside the lane width and its speed is 2 mm/s or less, the check uses only the measured movement and rotation. This estimate cannot predict sudden changes of direction or a new start from rest.

Before release, the driver also checks the turn between the box and the lane. It projects the dimensions of nearby cars onto the local direction at each sample. It allows 0.75 m for path error and 0.25 m for sample spacing. A car in the next box can block this turn even when the lane is empty.

The car waits with the brake on if the lane or the turn is occupied. A [stalled engine](vehicle-model.md#engine-stop-and-restart) takes 400 ms to start. The driver repeats both checks until it detects movement. After departure, the driver limits speed for cars ahead on the same path. It aims to stop 6 m behind a stationary car, measured between vehicle centres. Cars on pit routes stay in their lane.

## Release a field

Run `cargo run --release --locked --offline -- pit-test` from the `simulator` directory. The [test](../simulator/src/pit_test.rs) uses 24 synthetic boxes at intervals of 12.5 m. All routes use the same pit exit. The field stays in the boxes for one second. Slots 3 and 10 start with stalled engines.

The [field controller](../simulator/src/pit.rs) accepts one to 24 assignments. Each assignment specifies a slot, a route and the initial engine condition. Slot numbers must be unique and between 1 and 24. Gaps are permitted. Put the lowest slot nearest the exit. Check that no waiting car blocks the path from an earlier slot. The controller cannot change the order to clear a blocked path.

The controller gives permission to one waiting car at a time, in ascending slot order. It measures separation from the first motion of the previous car. The test sets a minimum interval of 560 ticks (1.4 seconds). The previous car must also pass its own merge point by 3 m. Removing permission keeps waiting cars in their boxes. Moving cars continue to drive.

Each route must cover the full test. Set a time limit for the run. The example runs for 130 seconds of simulation time. A contact ends the run after the current step. An error also ends the run. Start a new field to repeat the test.

### Check motion in memory

The [motion recorder](../simulator/src/motion.rs) uses two buffers. The caller can read the most recent complete set of samples. The first sample has tick 1. Each tick takes 1/400 second of simulated time. The slot identifies the car during the run. Samples stay in the original input order.

Each sample gives the vehicle centre in metres, heading in radians and speed in m/s. The four wheel angles are cumulative radians in this order.

1. Front left
2. Front right
3. Rear left
4. Rear right

The recorder estimates rotation from the distance that each wheel moves in its direction of roll. It uses the steering angle at the front wheels. It uses a track width of 1.6 m and a wheel radius of 0.33 m. The default model uses free rolling. The circuit app can apply a [calibrated wheel response](vehicle-model.md#wheel-rotation-under-load). It cannot measure wheel lock or spin. It does not send data to a server.

## Set speed from geometry

The driver samples the horizontal route at intervals of at most 0.5 m. It estimates curvature from the current point and one point on each side. It sets a speed target for each point. These values are estimates for the dry test surface.

| Setting | Pit lane | Circuit |
| --- | --- | --- |
| Distance to each adjacent point used to estimate curvature | 3 m | 10 m |
| Target lateral acceleration | 4 m/s² | 12 m/s² |
| Deceleration for a bend | 7 m/s² | 9 m/s² |

On the circuit, the driver uses the lowest speed target from the current point to 4 m ahead. This gives the brakes time to act. The driver then calculates the speed limits backwards from each bend. For traffic, it keeps the longer stopping distance based on 7 m/s².

The steering controller looks ahead by 3 m plus the distance the car travels in 0.65 seconds. Between 16.5 and 21.5 m/s on the circuit, it gradually reduces this time to 0.55 seconds and increases the steering response. This helps the car change direction between short bends.

The speed targets are at most 5.5 m/s through the first 18 m or the merge, whichever comes later. The limit then increases to 16.5 m/s in the lane and 65 m/s on the circuit. The driver stops the test if the car moves more than 2 m from the local path. The [lap clock](offline-timing.md) checks road limits separately.

## Repeat the tests

Run the following command from the `simulator` directory.

```powershell
cargo test --release --locked --offline --test circuit --test corner_pace --test traffic_braking
```

The [corner tests](../simulator/tests/corner_pace.rs) compare left and right turns with radii of 36 m and 100 m. They also check the heading at the exit of four alternating bends. The [traffic test](../simulator/tests/traffic_braking.rs) checks the speed through the pit exit. It then checks that the car brakes early and stops 5 to 7 m behind a stationary car.

The [public tests](../simulator/tests/pit_departure.rs) use a wall, an empty lane, approaching traffic and a stopped leader. The [synthetic circuit](../simulator/tests/circuit.rs) has five gates. The car must cross them in order and return to the first gate. The test changes the sample spacing on straights, elevation and time at rest. The gate times must stay the same.

The [optional tests](../simulator/tests/driver_private.rs) require the four original position recordings in a common coordinate system. Keep these files private. Set each variable to the full path of the corresponding CSV file.

| Variable | Car | Test |
| --- | --- | --- |
| `ACC_BOT_REFERENCE_OUT` | 6 | Pit departure |
| `ACC_BOT_TRACE_26` | 26 | Through traffic and one lap |
| `ACC_BOT_LONG_TRACE` | 76 | Pit departure and one lap |
| `ACC_BOT_TRACE_93` | 93 | One lap |

Run this command from the `simulator` directory.

```powershell
cargo test --release --offline --locked --test driver_private -- --ignored --nocapture
```

The tests use a merge at 18 m and a pit exit at 300 m. Cars 6 and 76 each wait for car 26 in a separate test. Each pair must cross the merge and the 100 m gate without contact. These tests use no circuit walls.

One more test uses all four routes at the same time. The test assigns slots 2, 3, 7 and 9 in order of departure. Two cars start with stalled engines. All four must cross a shared gate within 25 seconds. The gate is 32 m along the route of car 6. These slot numbers are test inputs.

The lap checks start at a local gate 640 m from each box. The centre of the car must pass four more gates in order and return to the first gate in the forward direction. The permitted lateral offset at each gate is 2 m. The tests also check local path progress. The recordings do not establish the official timing line or lap validity.
