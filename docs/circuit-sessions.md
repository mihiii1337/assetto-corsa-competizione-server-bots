# Circuit sessions with Native Engine

The Windows release includes 25 layouts. Select **Session**, **Native Engine** and **Change circuit**. Choose the circuit that runs on the server. You can go directly to [Prepare the server](#prepare-the-server) and [Start and stop the bots](#start-and-stop-the-bots). You do not need a separate circuit folder.

The Rust driver runs without the installed game. A human driver needs a game client to see the cars on the server. To use your own measurements, open **Local circuits**. In the separate **Circuit Sessions.exe** build, this page is called **Circuit sessions**.

## Prepare the server

1. Use a server that you have permission to operate. Set `registerToLobby` to `0` in the active ACCD configuration. Check this setting before you start the bots. The server can send valid lap times to the public lobby. A private IP address does not prevent this.
2. Select practice or qualifying before the race. Set `shortFormationLap` to `1` and `formationLapType` to `3` in the server settings. The tests used a 30-second countdown.
3. The app requests race numbers 101 to 124. If the server assigns a different number, use that number to find the car in the results. The driver name still shows the requested number. Permit car model 35. Allow one connection and one free pit box for each bot. The grid can have a maximum of 24 slots. Include human drivers and empty slots in this count.

### Wait for the race start

The server controls the start. The app waits up to five minutes for the green signal after the server releases the grid. The wait on the grid does not use this time.

The server sends the formation length separately from the start procedure. A short formation uses the approach to the green zone. A full formation uses the circuit grid. The server assigns the slots in both cases. The calculated positions can differ from the painted grid boxes.

On the short staggered grid at Austin, each set of consecutive local slots forms a group. The Native Engine uses the server ID of the car immediately ahead of each group. It uses the position and speed of that car to limit the speed of the group before green. For example, if the local slots are 1 to 3 and 19 to 21, the second group follows the car in slot 18. If a group must stop on a slope, its cars hold the brake.

If reports stop, the simulator keeps the limit for up to 3 seconds after its last sample of that car. After 100 ms, it also limits the group to the last speed of that car. If the car ahead stays at rest for 15 seconds, the group can proceed when the lane is clear. The green signal removes this limit.

For both lengths, the server must supply the formation marker and the two green zone limits in the correct order. Only a short formation requires space for the front row in the approach zone. The `--start-plan` command always checks the short approach, even if the server selects a full formation.

For a full formation or start type 0, the app adds the time for one lap at 70 km/h to the limit. It adds this time only once. The total limit is one hour from grid entry. This allowance does not change the speed or the start positions.

If the app reports no green signal, check the start settings and the position of the lead car. Use type 3 for the short start test.

## Prepare the files

These steps apply to local files only. The app writes imports and recordings under `data/` next to the executable. Create the destination folder there before you start. Do not use a junction or a symbolic link.

1. Open **Local circuits** in **Server Bots.exe**. You can also [build the independent Windows app](../BUILDING.md#build-the-independent-windows-app) and start **Circuit Sessions.exe**.
2. Find the [file name for the circuit](assigned-driver.md#select-a-local-layout-by-server-id). Put all files in one folder. The default is `data/circuits/` for **Server Bots.exe** and `data/independent/circuits/` for **Circuit Sessions.exe**. Select **Folder** to choose it. The app saves the path when you start the bots with local files.
3. Supply the racing line, recorded heights, sector positions and one source for the pit lane. For example, use these files for the Red Bull Ring.

   | File | Function |
   | --- | --- |
   | `spielberg-raceline.csv` | Road path in game coordinates |
   | `spielberg-positions.csv` | [Recorded heights](local-outlines.md#add-height-from-a-recorded-drive) |
   | `spielberg-segments.json` | [End of sectors 1 and 2](local-outlines.md#measure-sector-positions-on-windows) |
   | `spielberg.private.lane.json` | [Pit lane and boxes](local-outlines.md#record-pit-boxes-and-height-on-windows) |

   You can replace the lane file with [a drive and its markers](measured-pits.md). Do not keep both sources in one folder. Keep these files outside Git.

## Import a practice file

You can supply your own measured positions and sector crossings. The command needs no game, replay, log or server. Keep the source file and all measurements outside Git.

In **Local circuits**, select the circuit and the destination folder. Select **Import practice…** to open a JSONL file. Use **Stop import** to cancel the import before the app saves the files. The app checks the folder again when the import ends.

To use the command line, [build the standalone driver](../BUILDING.md#build-the-standalone-driver) from this source.

1. Select an existing folder. To estimate all four files, start with no files for this circuit. To keep a racing line, put it in this folder. Start the line at the finish. Keep any matching height, sector and pit files with it.
2. Use the [exact circuit file name](assigned-driver.md#select-a-local-layout-by-server-id) in lowercase, even when the racing line does not yet exist. For example, use this command for circuit ID `barcelona`.

   ```text
   driver --import-practice tracks/catalunya-raceline.csv session.private.jsonl
   ```

3. Check the report. The driver tests the complete set in a temporary folder. It adds only the missing files. If a check fails, the driver adds no files. If a disk error interrupts a write, check the folder before you try again.
4. Select the folder in **Local circuits** and select **Refresh**. Verify the pit box order, exit, walls and timing lines against your measurements. The driver cannot verify the circuit ID against real geometry.

### Practice file format

Use UTF-8 without a byte order mark. Put one JSON object on each line. Use up to 16 KiB per line, including the line ending, and 128 MiB per file. This example shows the header and two stationary frames. The [command test](../rust-bridge/tests/import_practice.rs) generates a complete session on a synthetic circuit.

```jsonl
{"track":"barcelona","player":77}
{"ms":0,"cars":[[42,10,7,20],[77,20,7,20],[5,30,7,20]]}
{"ms":40,"cars":[[5,30,7,20],[42,10,7,20],[77,20,7,20]]}
```

- `track` is the server circuit ID. `player` identifies one car in every frame. Use the same 2 to 25 cars throughout. Give each car a different integer ID from 0 to 2147483647. The order can change.
- `ms` is elapsed time in whole milliseconds. Start at 0. Use 32 to 100 ms between frames. The recommended interval is 40 ms. The maximum duration is 1200 s.
- `cars` contains one `[id,x,y,z]` entry per car. Use the centre of the car in metres. X and Z are horizontal. Y is height. Use the same origin and axes as the circuit. Each coordinate must be between −100000 and 100000 m.
- To add sector crossings, include `"splits":[[42,1,37215]]` in the frame at 37240 ms if the previous frame was at 37200 ms. Car 42 crossed the end of sector 1 at 37215 ms. Each entry is `[id,sector,ms]`. Use sectors 1, 2 and 3 in order. Sector 3 ends at the finish. Use the frame clock. Put each crossing after the previous frame and up to and including the current frame. Include at most one crossing per car per frame. Omit `splits` when there are no crossings or the sector file exists.

To estimate a pit lane, keep all cars parked for the first 500 ms. Include a continuous pit exit with a 50 km/h limit. The importer excludes the player from the box list. It numbers the other boxes from the exit towards the rear of the lane. For the example above, if the lane goes towards increasing X, slot 1 belongs to the box of car 5. Slot 2 belongs to the box of car 42.

To measure sectors, supply crossings of all three lines for at least three cars. To [estimate a racing line](#how-the-recorder-estimates-a-line), supply at least five cars that cross the finish at different times. Include the out lap, a complete lap and at least 30 m more. Use a longer session if the measurements fail the checks.

## Record missing files on Windows

Use one timed single-player practice. The recorder does not connect to a server. It does not create a Game Engine profile.

1. Select an existing local folder. Choose one method.
   - **Estimate a racing line (experimental).** Use a folder with no files for the selected circuit. You can keep the files for other circuits in this folder.
   - **Use your own [racing line](local-outlines.md#use-a-racing-line-without-conversion).** Copy it to the folder. Use the exact [file name for the circuit](assigned-driver.md#select-a-local-layout-by-server-id), for example `misano-raceline.csv`. Start the line at the finish.
2. In **Local circuits**, select the circuit and the folder. Select **Refresh** if you changed the files. If measurements exist without a racing line, supply the matching line or select an empty folder.
3. In Assetto Corsa Competizione, start a timed single-player practice on that circuit. Use a custom race weekend. Use 24 opponents to estimate a line. With your own line, use 3 to 24 opponents. Use at least 5 if the log has no car IDs. Use 24 for a full field. Use a pit speed limit of 50 km/h.
4. In the garage, select **Record** in the app. Wait two seconds with all cars in their boxes. Select **Drive** in the game. Stay in your pit box. Keep the practice session open.
5. Allow time for the out lap, a full lap and at least 30 m more. The app shows the practice time and car count. The default duration is 300 seconds or 900 seconds on the 24-hour circuit. You can set 60 to 1,200 seconds before you start.
6. Wait for the file check. To cancel the capture, select **Stop recording**. Check the box order, pit exit and sector lines before you start the bots.

The app checks the complete set in a temporary folder. If a measurement fails, it adds no files to your circuit folder. It keeps existing files. If a disk error interrupts the final writes, check which files were saved. Select **Refresh** and record the missing files again. To replace a measurement, use a new folder.

The recorder uses the local graphics data. To find missing timing lines, it also reads the [practice log](local-outlines.md#measure-sector-positions-on-windows). It does not copy the log to the circuit folder. Keep all measurements private.

### How the recorder estimates a line

The recorder looks for the finish at the times of sector 3 events. It excludes speeds below 18 m/s to remove pit traffic. At least five different cars and five different times must agree. If the log has too few events with car IDs, the recorder checks the times without IDs. It rejects two locations with similar support.

The recorder looks for a continuous drive that returns to the same position and direction. A gap above 0.25 s or a speed above 119 m/s breaks the drive. On the 24-hour circuit the recorder excludes the short GP loop. At least three cars must have similar lap lengths. The recorder starts each line at the finish. It checks the sectors, elevation and pit lane together before it saves any files.

The recorder first checks up to six lines. If all checks fail, it can test up to six more lines. It also continues the search if an adjusted lane needs an estimated transition to the circuit. It keeps the first complete set as a backup. If a later set passes with a measured merge, the recorder can use that set instead. The recorder never combines files from different attempts.

If these lines fail the checks, the recorder can try a straight section near the boxes. It uses two points on the same lap. It moves the estimated line away from the boxes by a maximum of 1.75 m. It makes the change gradually at each end. It keeps the measured box positions. It checks the sectors, heights and pit lane again. It does not change a line that you supply.

If the report says that the app straightened the line, check both sides of the straight. Check the full width of each car near the pit wall. If all attempts fail, read the last error for each method. If the message identifies a box, check its position and the pit path. Allow more time for practice or supply a racing line. Check the line in **Offline race** with **Track map** before you connect to a server. Check the walls, track limits and pit exit in the game.

### Recording test limits

With an empty folder, the recorder created four files for each of the 25 circuits. It used local practice recordings and log events. Only Spa needed a change to the estimated racing line. The recorder also made a set from a second practice at Spa with 24 opponents. Both tests used saved samples and reconstructed times. These tests cannot confirm the distance to a wall.

With matching racing lines, the recorder created all 25 file sets from the same recordings. In the offline practice test, each of 24 cars completed a valid lap on each circuit. This test used archived positions and log events. The test reconstructed the recording times from the local files. It did not test a new live capture or a server connection on each circuit.

The recorder [adjusted the pit path](local-outlines.md#record-pit-boxes-and-height-on-windows) at Brands Hatch, Donington, Laguna Seca, Spa, Valencia and Zolder. It also filtered a short height change at Laguna Seca. Check the pit walls, speed limit and merge point in the game. The simulator cannot identify barriers from the racing line.

To replace a pit path from an earlier version, use a new folder. The recorder keeps the previous files. In one offline test, the maximum distance to the nearest of 24 recorded departures was less than 0.03 m at Donington, Laguna Seca and Valencia. The test used the saved lane points from the end of the speed limit to the join. The driver can correct the last 15 m when it loads the lane. Check the actual path in a private session before use.

## Use local gearing

This step is optional. The app starts with the model transmission. A recording supplies five or six effective ratios. It can also supply the engine speed for a shift to a higher gear. This setting changes drive force, engine speed and shift timing. It does not replay the recorded controls.

The app requires valid measurements for gears 1–5. If you selected sixth gear, the same checks apply to that gear. The app rejects the recording if any required gear has insufficient or unstable data. If you never selected sixth gear, the app [calculates its ratio](vehicle-model.md#measured-gearing-for-a-field) from the measured fifth gear ratio. It keeps the default model's spacing between fifth and sixth gear.

1. Stop the bots. Select **Load gearing…** in **Local circuits**. Select a [55-channel MoTeC recording](recorded-inputs.md) with the extension `.ld`. The file size limit is 128 MiB. Use the same car and setup that you want to simulate. The reader does not check the model name.
2. Use a recording with at least five separate intervals of 200 ms of straight acceleration in each required gear. Keep the clutch released. Avoid the pit limiter. If the shift data are insufficient, the app uses the model threshold of 7,900 rpm.
3. Check the gearing label and the shift speed. **Calibrated gearing** indicates six measured ratios. **Gears 1–5 measured / Model 6th** indicates a calculated sixth gear ratio. Move the pointer over the label to see the ratios and the engine speed adjustment under braking. If the load fails, the previous selection stays active.
4. Select **Offline race** to test the setting without a server. Check speed, gear and engine speed. Return to **Local circuits** to test your files. To use built-in measurements, select **Native Engine** on **Session**. The app applies the same calibration to the pit checks, all drivers, later arrivals and the race grid.
5. Select **Use model default** to clear the calibration. The app keeps the ratios, the source of the sixth gear ratio and any shift, brake and wheel estimates in memory across circuit changes. It does not save the recording, its path or the calibration. When you close the app, the setting expires. Game Engine uses its own driver.

The app estimates the reduction in engine speed during sustained hard braking from the same `.ld` file. It does not measure wheel slip. The model limits the reduction to 6% and smooths the engine speed for 80 ms during a downshift under braking. If too few samples agree, the model makes no braking adjustment.

If the recording has [four wheel speed channels](recorded-inputs.md#check-the-wheel-speeds), the app also estimates how the wheels turn under load. Move the pointer over the gearing label to check the response for each axle. If the check fails, the app shows **Wheel speed from free rolling**. If the recording has enough turns in both directions, the label also shows the [rear speed difference per unit of yaw rate](vehicle-model.md#rear-wheels-under-power-in-a-turn). A negative value means that the inner rear wheel can turn faster under power. Otherwise the two rear wheels use the same drive factor. These estimates change the wheel angles and the four speed codes that the driver sends. They do not change the motion of the car.

For a separate offline check, use the independent Windows app. Give a recording and an optional map. Without a map, the check uses Oval and Mixed. The exit code is 0 for success, 1 for a failed check or 2 for an incorrect argument list.

```powershell
$test = Start-Process -FilePath '.\Circuit Sessions.exe' -ArgumentList '--check-gearing ".\run.ld" --map ".\tracks\misano-raceline.csv"' -WindowStyle Hidden -Wait -PassThru
$test.ExitCode
```

## Check pit walls offline

1. Select a circuit and a folder with a complete layout. Load the gearing first if you use measured ratios. Keep the bots stopped.
2. Select **Check pit walls…**. Open a private [wall file](measured-pits.md#check-the-car-body-against-measured-walls) for this circuit. The file must contain the positions of the wall faces in the coordinate system of the pit lane. The app cannot find these positions from the racing line.
3. Wait for the report or select **Stop check**. The app simulates the practice departure from each available box with the selected gearing and no external traffic. It makes no server connection. It does not save the wall file or the report.
4. Open **Box results**. Check the boxes with contact or possible contact first. The app sorts the boxes by the lower bound of the gap, then by the smallest sampled gap. Move the pointer over the sample gap to see the car centre. Move it over the lower bound to see the end tick of the interval. The sample and the interval can occur at different times.

| Result | Meaning |
| --- | --- |
| Contact | The car rectangle touched or crossed a supplied segment at a sample. |
| Possible contact | The samples have a positive gap. The check cannot confirm separation between samples. |
| Clear | The lower bound is positive for the supplied segments. |

The segment number starts at 0 and refers to the closest sample. The clock runs at 400 steps per second. The app rounds gaps down to whole millimetres. A positive gap below 1 mm has a separate label.

Select **Dismiss** to close the report. After you change a file, select **Refresh** and repeat the check. A positive result cannot confirm the position of an unmeasured wall. Check the path in a private session.

## Start and stop the bots

1. Select **Native Engine** on **Session** for a built-in circuit. For your own files, open **Local circuits**, select **Folder** and use **Refresh** after each change.
2. Select the circuit that runs on the server. For local files, the count shows how many sets the app found. The app checks the selected set at start.
3. Enter the server IPv4 address and the TCP and UDP ports. Select 1 to 24 bots. Enter the driver password only if the server requires it.
4. Select **Start bots**. The app saves the circuit ID, address, ports and group size. For local files it also saves the selected folder. It keeps the password in memory only. A change to the address or a port clears the password.
   - **Server Bots.exe** saves settings in `data/settings.json`. The two engines share the address, ports and group size.
   - **Circuit Sessions.exe** saves settings in `data/independent/settings.json`.
5. Check the pit boxes and speeds. In the race, check the grid positions. A car can cross the start line after release and before green. The driver keeps that time if the car completes the first sector at or after green. The driver sends no sector times before green. Check all three sector times and the first lap in the server results. The table shows the times from the driver.
6. Select **Stop bots** to disconnect all drivers before you change the circuit.

### Change the driver list

Use these controls when the pit lane is open in practice or qualifying. They are unavailable from the flag and during the race.

- Select **Add bot** to connect one more driver. The server assigns the number and pit box. The limit is 24 local drivers.
- Select **Remove** in the row of the assigned race number. To disconnect the last driver, select **Stop bots**.
- Wait for the result before you change the list again. The **Bots** field keeps the initial count for the next start.

If the server refuses the new connection, the other drivers continue. The app does not retry. It waits up to 12 seconds for the first UDP heartbeat.

### If a driver loses the connection

If a TCP connection closes or a driver receives no UDP heartbeat for 10 seconds, the app can remove that driver. The other drivers keep the session clock and their lap times. If the first driver leaves, the next connected driver supplies the traffic data and the final order.

- **Practice and qualifying**. The pit lane must be open. The other drivers keep their pit boxes.
- **Race**. The cars must be under green before the flag. All connections must have the same grid and the full set of race markers for this session. The other cars keep their positions and original grid slots. The app shows the results for the remaining cars. You cannot add or remove drivers manually during a race.

**Last disconnect** shows the simulation step, race numbers and reason for the most recent loss. The app does not reconnect the drivers. Check the server before you use **Add bot**. A disconnect message does not confirm a request to add or remove a driver.

If a UDP heartbeat timeout occurs, check the car number in the error message. If other cars continue, **Last disconnect** includes one sample for the affected group. If the group stops, the first error can also include a timeout report for another car from the same check.

- **Last motion packet** gives the time since the app last read a complete motion packet on that connection. A motion packet cannot replace a heartbeat.
- **Maximum poll gap** gives the longest time between local UDP checks since the last heartbeat. **Largest batch** gives the largest number of packets read in one check, including the check that received the heartbeat. The limit is 256. This number does not tell you how many packets are still in the socket.
- **Previous heartbeat interval** compares the last two receipt times with the time stamps in those packets. The app omits this comparison if it has only one heartbeat or the server clock goes back. This comparison does not measure the delay in one direction.

These values apply to one connection. They cannot tell you if the server sent the missing heartbeat.

The group stops if all connections fail. It also stops if an active driver loses the connection before the pit lane opens, at a session change, on the grid, during formation or from the flag. An invalid session clock stops the group.

The server can pause while it saves results. After all local drivers finish practice or qualifying, the app waits for the next session clock. If a heartbeat times out and all drivers have received no heartbeat for at least 8 seconds, the app can wait up to 15 seconds from the oldest last heartbeat. This wait can start only before the next grid or clock arrives. The app continues to check the connections. It does not move the cars or change the group during this wait. A closed TCP connection still stops the group.

If the server restarts the same session or resets the weekend, check the circuit and start a new group. The app stops the previous group even if the session index stays the same.

### Read the race results

Use one group for one race. Start a new group in practice or qualifying for the next event.

During race overtime, the server can move the deadline when the leader finishes. The Native Engine accepts one extension of up to one overtime period. The session and the previous time intervals must stay the same. The cars continue to drive. The app keeps the laps and sector times.

A server can end overtime when all drivers finish. The app reads the final order from the first connection in the group. It checks the session index, session type, car IDs and race numbers. It discards the tables from earlier sessions. When the app gets a matching result, it stops the group. It does not wait for the scheduled deadline.

**Server results** shows your cars in the order from the server. **Grid** gives the starting slot. **Position** includes cars from other groups. **Change** gives the number of places gained (+) or lost (−) from the grid. **Laps** and **Best lap** come from the same result. A blank time mark means that the server supplied no valid best time.

If the local race ends first, the app waits up to two seconds for the result. It sends no more motion or lap messages. If the app cannot confirm the result, it disconnects the bots and shows a warning. **Last local data** shows the last speed and times that the app recorded. Use the server file to check the finish order. A session change before the local finish without a matching result still causes an error.

### Find the cause of a group stop

For **Native Engine** in **Server Bots.exe**, open `data/native-stops` next to the application. For **Circuit Sessions.exe**, open `data/independent/native-stops`. Sort the files by the time of the last change. Open the newest JSON file. Each app keeps up to eight records. Each record uses at most 1,024 bytes.

| `last.reason` | Meaning |
|---|---|
| `manual-stop` | The app requested a stop. |
| `worker-failure` | The worker could not start or continue the session. Check the message in the app. |
| `simulation-delay` | The next simulation batch was more than two seconds late. Check `last.lateBatch`. |
| `connection-loss` | A lost connection caused the group to stop while other connections remained. |
| `all-connections-lost` | The worker detected the loss of all remaining connections. |
| `confirmed-finish` | The server sent a matching result. |
| `local-deadline` | The local race clock expired. The worker did not get a matching result. |

`startedUnixMs` gives the start time in milliseconds since the Unix epoch. `elapsedMs` includes setup. The `last` object gives the session, phase, simulation tick and number of active connections before shutdown. One tick is 2.5 ms.

Only a stop for a simulation delay has a `last.lateBatch` object. It gives elapsed times in whole milliseconds. The test for the two-second limit uses the full precision of the clock.

| Field | Measurement |
|---|---|
| `delayMs` | Time past the deadline for the next batch. |
| `intervalMs` | Time from the start of the last simulation request to the check that stopped the group. |
| `processMs` | Time to prepare and process that request. |
| `sendMs` | Time to send the updates for that request. |
| `reportMs` | Time in the report function for that request. |
| `pollMs` | Total time to check the connections after that request. |

The interval also includes other work and waits. A delay can accumulate over many intervals. These measurements include time when the operating system did not run the worker. They do not identify the cause of the delay.

For a start problem, check these two values from the server welcome for the first car in the initial group. Both values are null if the worker did not enter the clock wait.

- `last.initialFormationType` gives the start procedure. Zero is a procedure code.
- `last.initialShortFormation` gives the formation length. The value is `true` for a short formation and `false` for a full formation. An older report can omit this field.

For a race, check `last.startOrder`. The three times use the same local clock in milliseconds. This clock starts after the initial connections. It does not include setup time.

| Field | Meaning |
|---|---|
| `firstTableMs` | First receipt of a valid race table that includes the local car on that connection. |
| `firstOneLapGapMs` | First receipt of a table in which the leader has exactly one more lap than the local car. |
| `greenMs` | Time for green that the engine accepted. The engine keeps the original release time if a later clock message changes the offset. |

The worker keeps the earliest receipt across the group. The two tables can come from different connections. A later correction does not erase the first gap. A null value means that the worker did not record the item. If the worker stops early, the object can be absent.

The server can send the grid and the first race table before the race clock. If the grid includes the local car, the worker keeps the receipt times until the clock confirms the race. A replacement grid, a result message, a reset or a clock for another session cancels these pending times.

A race clock without times identifies the session. The worker waits for a clock with times and the same session index before it uses the observations.

Compare `firstOneLapGapMs` with `greenMs` only if both values are available. A lower value indicates receipt before green. Receipt times have a resolution of 1 ms. Treat a difference of less than 1 ms as uncertain. The record does not show the time of transmission or the game display. It does not change the grid or add a lap.

`heartbeatTimeouts` counts timeouts after a car receives its first UDP heartbeat. If a car receives no initial heartbeat, the worker reports a startup error. This error does not increase the count. A timeout cannot identify where the signal was lost.

For a race, compare `firstDeadlineMs` and `extendedDeadlineMs`. Both use milliseconds from the local race start. A null value means that the worker did not record that deadline. Only a matching result sets `serverResults` to true.

The worker writes one record after it releases the connections. A forced exit or a file error can prevent the write. A missing record cannot prove that the app crashed. Do not publish the contents of your data folder.

### Check the countdown

The driver waits for all clients to receive the same grid. The session clock continues during this wait. If the grid arrives 0.8 seconds after the start of a 30-second countdown, 29.2 seconds remain.

Use the start zone and the green signal from the server to check the start. The front row can pass the start of the zone before the server gives green. An offline test with a fixed approach distance and time can give a different position.

### Check the time of car updates

Use a local test server. Select Misano, one minute of qualifying and a three-minute race. Allow 24 drivers. Set the TCP port to 49632 and the UDP port to 49631. Use no driver password. Disable lobby registration and LAN discovery. Keep the server on an isolated network.

Run this test from the project folder. Replace the example path with the folder that contains your local measurements. To test two groups, run the same command in two terminals during qualifying. Use one terminal per group.

```powershell
$env:BOT_TEST_LAYOUTS = (Resolve-Path -LiteralPath 'D:\Measurements\circuits').Path
$env:BOT_TEST_TRACK = 'misano'
$env:BOT_TEST_CARS = '12'
$env:BOT_TEST_FINISH = '1'
cargo test --locked --profile release-test --manifest-path rust-bridge/Cargo.toml --no-default-features --lib -- --ignored --exact independent::stream::private::trials::drive_private --nocapture
```

Check that one test passed in each terminal. The test checks the time in each motion packet before transmission. It uses the clock for heartbeat replies. It also checks that the sample time has passed. Compare the grid slots, lap times and three sector times with the server results.

To require a server result, set `$env:BOT_TEST_RESULTS = '1'` before you run the test. This option also enables the finish check. Allow time for all cars to set a valid lap. Check the `Server results` line against the saved race file. Compare each car by race number. With two groups, the position numbers in one group can have gaps. Remove the variable after the test.

A server warning about a future timestamp can include a clock correction. If this occurs, compare the packet time with the server time before and after the correction. A delay in the first update after a clock reset can affect later corrections. See [issue #141](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues/141).

## Check all 25 local circuits

Use the [sector recorder](local-outlines.md#measure-sector-positions-on-windows) if you need to measure the sector lines. Keep the measurements on your computer. This test requires two sector positions for each circuit. It does not accept the default estimates for the 24-hour circuit.

Run these commands from the project folder. If necessary, change the path to the folder that contains your circuit files.

```powershell
$env:BOT_TEST_LAYOUTS = (Resolve-Path -LiteralPath 'D:\Measurements\circuits').Path
cargo test --locked --profile release-test --manifest-path rust-bridge/Cargo.toml --no-default-features --lib -- --ignored --exact independent::stream::server_track::drive_from_24_pits_on_each_circuit --nocapture
```

Check that one test ran. The test has no network connection. It starts 24 cars in the pits on each circuit. Each car must complete a valid lap. The three sector times must be positive. Their sum must equal the lap time. The test stops at the first error.

To repeat this test with a measured transmission, set `BOT_TEST_GEARING` to the path of a local recording before you start the test. Remove the variable to use the model transmission.

The time limit is 600 seconds of simulated practice for each circuit. For the 24-hour circuit, the limit is 1,800 seconds. The test shows the time when all 24 cars have a valid lap. A car can complete more than one lap in this time.

## Compare the times with the server results

For a separate test, use the [private server procedure](#prepare-the-server). The local tests used three cars on each circuit. Each test started in qualifying. It included a short formation and a race. Each car had a valid race lap in the server results. The car numbers, lap times and three sector times agreed with the driver reports for all 75 cars.

This comparison checks the transfer and storage of times. It cannot show if a line is in the correct place. Check the location of the lines in the game.

## Test limits

- Tests use isolated ACCD servers. They check the network messages and saved times. They do not verify each pit box, track limit, collision or car position in a game client.
- For local files on the 24-hour Nürburgring layout, the app reads the sectors from `nordschleife-segments.json`. If the file or the `sectors` key is absent, the app shows a warning and uses 100, 8392 and 16784 metres. Correct invalid data before you start. Check the timing lines and pit order before you use a layout.
- The driver uses a short formation. Join before the race. Stop the group after the race if it is still connected. Start a new group for the next event.
- The source includes no private layouts. The simulator does not reproduce the original vehicle physics.
