# Drive on a local track outline

For the 25 built-in layouts in the [Windows release](../README.md#offline-race), select **Circuits** in **Offline race**. To test a local outline, use the same viewer or build the [separate viewer](../BUILDING.md#build-the-offline-race) or [standalone driver](../BUILDING.md#build-the-standalone-driver).

1. Put your JSON outlines or CSV racing lines in a local folder.
2. In **Offline race**, select **Track map** and **Choose map**.
3. Open a file and select **Start race**. The viewer runs a formation lap and two timed laps with 24 cars.
4. During setup, select a file and then **Start race**. During playback, select a different file in the list to start a new race immediately.

The menu lists maps in alphabetical order. The viewer checks up to 4,096 folder entries. It skips other CSV files and files with the suffix `-segments.json`, `-markers.json` or `.private.lane.json`. It always includes the file that you selected. **Choose map** lets you open a file from a different folder. The viewer does not save your selection.

## Use a racing line without conversion

You can use the [RaceIQ track folder](https://github.com/SpeedHQ/RaceIQ/tree/36a48078628d322c71d3f67674c43171a2329a3a/shared/data/tracks/acc) as local input. The app reads files on your computer. It does not download or change them. Keep the source information and the [license](https://github.com/SpeedHQ/RaceIQ/blob/36a48078628d322c71d3f67674c43171a2329a3a/LICENSE) with the data.

1. Select a file with a name such as `misano-raceline.csv`. Keep the suffix `-raceline.csv`. Use the header `x,z` and one pair of coordinates per line. Use commas between values and a point for decimals.
2. To use sector positions, put `misano-segments.json` in the same folder. Use the same prefix and the suffix `-segments.json`. The reader uses `sectors.s1End` and `sectors.s2End` as fractions from the first point.
3. If the file or the `sectors` key is absent, the reader sets local timing lines. This applies to `nordschleife-raceline.csv` in the linked version. If the sector data is incomplete or invalid, correct the file before you start.

Use **Local CSV** for a 400 Hz position recording alone. Use **Track map** for a racing line. Use UTF-8. The maximum size of each map or sector file is 8 MiB.

## Measure sector positions on Windows

Use the standalone driver from this source. Use a timed practice session in single-player mode. You do not need a server or a broadcast connection.

1. Copy the racing line to a new local folder. Use the [file name for the circuit](assigned-driver.md#select-a-local-layout-by-server-id). The first point must be at the finish. Keep the original files.
2. Select the same circuit in the game. Add at least three opponents. Allow time for the cars to leave the pits and complete a lap.
3. In the garage, start the recorder. For example, use this command for Zolder.

   ```powershell
   .\driver.exe --record-sectors ".\tracks\zolder-raceline.csv" 250
   ```

4. Select **Drive** within five minutes. You can stay in the garage. Keep the same session open until the command ends. The optional duration is 60 to 1,200 seconds of practice time. The default is 300 seconds. For the 24-hour Nürburgring layout, allow at least 900 seconds.
5. Check the number of cars in the report. The recorder creates `zolder-segments.json` next to the racing line. It does not replace a file. The output contains only the two sector fractions.
6. Test the new file with the same racing line, heights and pit lane in a separate local folder. Select **Refresh** in **Local circuits**. Check the sector times before you use the file.

The recorder reads positions from the graphics page. It reads the circuit ID and UTC times of sector events from the game log at `%LOCALAPPDATA%\AC2\Saved\Logs\AC2.log`. The maximum log size is 64 MiB. A missing event, an incorrect system clock or a gap of more than 100 ms can prevent a measurement. Keep the log and the measurements private.

The recorder uses one set of three crossings per car. A crossing must be within 7 m of the racing line. The finish must be within 5 m of the first point along the line. At least three cars and more than half of the cars with complete sets must agree within 4 m of the median at each line. The recorder uses the median distances along the filtered line. These positions are estimates. A common time delay can move all the measurements in the same direction.

If fewer than three cars have a complete set of split events with IDs, the recorder also checks split times without IDs. Each car and time can count only once at each line. At least five cars must pass the three lines in order. If another location more than 12 m away has almost as many votes, the recorder rejects the estimate. Use 24 opponents for this check. See [Record missing files](circuit-sessions.md#record-missing-files-on-windows) to make all three files in one session.

## Record height during practice on Windows

Use a Windows build of the standalone driver from the current source. This command reads the local graphics data of Assetto Corsa Competizione. Use a single-player session. No server is necessary.

1. Put the racing line and the optional sector file in one folder. Use a folder without a position file for that circuit.
2. Select the same circuit in the game. Set a timed practice session in a custom race weekend. Add opponents if you want to stay in the garage.
3. When the garage opens, start the recorder. For example, use this command for Silverstone.

```powershell
.\driver.exe --record-height ".\tracks\silverstone-raceline.csv" 245
```

4. Select **Drive** within five minutes to start the clock. Let at least one car complete a lap and 30 m more on the circuit. Allow time to leave the pits.
5. Wait for the recorder to give the number of positions. Open the racing line in **Track map**. Check the height and the grade.

The last argument is the duration in seconds of practice time. The range is 60 to 1,200 seconds. The default is 300 seconds. Use a longer practice session on a long circuit.

The recorder tracks up to 60 cars by ID in memory. It stops if the set of cars changes or the clock resets. After the clock starts, ten seconds without an update also stops the recorder. A stop can still give a file if a complete lap is available.

The recorder tests each car separately. It splits the drive at gaps of more than 0.25 s and speeds above 119 m/s. It uses the same map and height checks as the replay reader. It checks up to 48 candidate sections in total. If it reaches this limit before it finds a lap, use fewer cars or a shorter session.

The practice recorder first tries to use a lap without changes. It can retry a lap if only the grade check failed. It averages heights over 35 samples at 1 m intervals near the steepest section. The correction decreases to zero over 51 m on each side. A change of more than 0.5 m at any sample stops that attempt. The recorder then repeats the checks, including the 20% grade limit. Replay import does not use this correction.

The output contains one continuous pass with a short overlap. It has a new tick count and three coordinates. It contains no car IDs or lap times.

The example creates `silverstone-positions.csv`. The recorder keeps any existing file. Keep the local measurements private. A height recording does not supply pit boxes or a profile for server sessions.

## Record pit boxes and height on Windows

Use the standalone driver from the current source. This test estimates one common pit exit for the offline simulator. Use a circuit with a 50 km/h pit limit.

1. Put the racing line and the optional sector file in a local folder. Keep the measurements outside Git.
2. Start a timed single-player practice session in a custom race weekend on the same circuit. Add 1 to 24 opponents. Use 24 for a full field.
3. In the garage, start the recorder before you select **Drive**.

```powershell
.\driver.exe --record-layout ".\tracks\silverstone-raceline.csv" 245
```

4. Wait two seconds with all cars in their boxes. Select **Drive**. Stay in your box. Let the opponents leave the pits and complete a lap. Use the same time limits as for the height recorder.
5. Check the messages. The driver requires a complete pass on the selected circuit. It saves `silverstone-positions.csv` if this file is missing. It keeps an existing height file. It can save height even if it cannot make a pit lane.
6. If a lane passes the checks, open `silverstone.private.lane.json`. Check the box order, the speed limit marker, the point to give way and the path to the circuit. The driver does not replace a pit file.
7. Test the first slot with the [standalone driver](assigned-driver.md#start-in-the-pits). Check that the reply has `"ok":true`.

```powershell
'{"op":"pits","session":"practice","epoch":1,"releaseMs":0,"cars":[{"number":6,"slot":1}]}' |
    .\driver.exe --field --map ".\tracks\silverstone-raceline.csv" --pit-lane ".\tracks\silverstone.private.lane.json" --timing default
```

The recorder excludes your car from the box list. It assigns local slot numbers from the front of the lane to the rear. It estimates the end of the speed limit from acceleration. It uses the distance to the racing line to estimate where cars must give way. It extends the lane behind the last box and joins the exit to the racing line.

The recorder uses the last parked positions before the clock starts. A gap while a car stays in its box can start a new trace. A gap after departure ends the trace.

If all initial paths fail, the recorder looks for a drive that ends within 0.10 m of the racing line. It keeps the measured exit after the limiter. The driver can [check traffic twice](measured-pits.md#a-lane-that-comes-near-the-circuit-twice). If no drive passes these checks, the recorder can estimate a different path. It can move the path up to 1.2 m away from the boxes and up to 4.3 m away from the racing line. It can also extend the speed limit and move the point to give way.

For an adjusted lane, the recorder first tries to keep the recorded merge. From the first possible merge, it searches up to 50 m for a point within 0.10 m of the racing line. It checks the distance at each metre through that point and for 12 m more. Each distance must be less than 1.8 m. If no route passes the checks, the recorder tries a gradual transition to the racing line.

The simulator checks all departures again. If the app reports an adjustment, check the wall clearance and merge point in the game.

The checks cannot locate barriers or verify the official markers. If no exit passes the checks, use the [manual procedure](measured-pits.md). A local layout does not supply server assignments or a live profile.

## Import height from a saved replay

The standalone Rust driver can make a position file from a local Assetto Corsa Competizione replay. The viewer can then read the height. The game can stay closed.

1. Put the racing line and its optional sector file in a local folder. Use a folder without a position file for that circuit.
2. Select a saved replay with a complete lap on the same layout. Include at least 30 m more on the circuit. Use the command below with your file paths.

```powershell
.\driver.exe --import-height ".\tracks\spielberg-raceline.csv" ".\session.rpy"
```

3. Check that the driver reports the number of saved positions. In this example, it makes `spielberg-positions.csv` beside the racing line. The driver does not replace an existing file.
4. Open the racing line in **Track map**. Start a race and check **Grade**. Keep the replay and the position file private.

The reader checks one car at a time. It uses the first continuous pass that meets the height checks below. It splits a drive at a clock reset, a gap of more than 0.25 s or a movement faster than 119 m/s. It interpolates the positions at 400 Hz. Interpolation does not increase the accuracy of the recording.

The output has a new tick count and three coordinates. It contains the matching pass and the overlap for the height check. It contains no names, identifiers, controls or recorded lap times. The driver checks the selected section again before it writes the file.

### Import limits

- The reader supports one replay format with a header that starts with the bytes `19 00` in hexadecimal. It checks the position records and the adjacent timestamps. Other versions can use a different format.
- The maximum input size is 256 MiB. The reader checks up to 48 sections of almost 2,000 s each. For a long drive, consecutive sections overlap by at least 1,000 s. A saved pass, including the overlap at the end of the lap, must fit in 400,000 samples at 400 Hz. If a pass fails the grade check, the reader looks for a later pass.
- A replay can contain a full lap outside the permitted distance from the map. If the import fails, check the layout and try a different replay. The driver does not fill missing bends with a flat road.
- This command does not supply a pit lane, a starting grid or a live profile. Use a separate [pit layout](measured-pits.md) for practice or qualifying.

## Add height from a recorded drive

1. Prepare a [400 Hz position file](../simulator/README.md#run-a-race-on-a-closed-circuit) with the header `tick,x_m,y_m,z_m`. Start at tick zero. Use at most 400,000 positions and 24 MiB. Keep your recording private.
2. Use the same circuit, coordinate system and direction as the racing line. Record a complete lap and at least 30 m more. You can start at any point. A pit exit can require more distance.
3. Put the recording beside the racing line. For example, use `misano-positions.csv` with `misano-raceline.csv`. Select the racing line in **Track map**. The standalone driver reads the same files with `--field --map misano-raceline.csv`.
4. Start the race. Select a car. Check **Grade** and the height relative to the green signal. To test the flat road again, move the position file to a different folder and start a new race.

The reader estimates the height at each metre of the racing line. It uses successive crossings within 10 m of the line. It checks that the two passes agree within 0.5 m in height over approximately 20 m. It first smooths the height over approximately 24 m.

The maximum slope is 20% in each direction. If the first estimate exceeds 20%, the reader can try a 32 m interval for the full lap. This second check is possible only if the peak is at most 21% and the total distance above 20% is at most 8 m. The reader rejects the pass if any slope still exceeds 20%. If a position file fails a check, the app shows an error.

The simulation uses the slope for vehicle motion. It keeps the original horizontal map, grid and sector positions. The recording supplies no steering, speed or pedal inputs. Kerbs, suspension movement and differences between driving lines can affect the estimate.

### Check a bridge

Use a height file for circuits where one road crosses above another road.
The local simulator checks the road height under each car at the start of each step.
If the difference is more than 3 m, the contact calculation skips that pair of cars.
This check applies to simulated cars in practice, qualifying and races.
It does not change wall contact or the driver's checks for traffic.
A flat map cannot show the difference between the two levels.

## Input limits and JSON format

Supply one complete lap in the direction of travel. Use the same origin for all points. The limits below apply to both map formats.

For a JSON outline, use a UTF-8 JSON object. The `points` array contains pairs of horizontal coordinates `[x, z]` in metres. The optional `timingFromFirstPoint` key selects local timing lines. The reader ignores other keys.

- Give 32 to 100,000 points. Keep the file at or below 8 MiB.
- Keep both coordinates between −1,000,000 and 1,000,000 m.
- Keep each gap at or below 25 m. This includes the gap from the last point to the first. You can repeat the first point at the end.
- Use a lap of 500 m to 30 km. The lap must stay within these limits after smoothing.
- Include a straight section for the grid. Check that each timing line crosses the road only once.

The reader samples the path at approximately 1 m intervals. Two moving averages smooth the path across the join. The reader selects the 330 m section with the longest straight line between its ends. It puts the green signal 270 m into this section. The default timing line is 100 m after green. The sector lines are at one third and two thirds of the lap distance from green.

The road is 10 m wide. JSON outlines and CSV racing lines without a position file give a flat road. The map supplies no walls, pit lanes, grid coordinates or official timing lines. For the standalone driver you can supply a [pit layout](assigned-driver.md#supply-a-pit-layout) and [timing distances](assigned-driver.md#read-sector-times-during-a-lap).

## Use the first point as the finish

To supply local sector positions, start the point list on the finish line. Add the optional key `"timingFromFirstPoint": [0.27, 0.64]` next to `points`. In this example sector 1 ends at 27% of the lap. Sector 2 ends at 64%. Measure both fractions from the finish in the direction of travel. Use two increasing numbers between zero and one. Omit the key to keep automatic timing.

The white line in the viewer marks the finish at the first smoothed point. The green line marks the start signal. The reader keeps the signal on a straight with space for the grid. A sector can contain the green signal. A car can travel most of a lap after green before its first timed lap starts.

Use `--timing default` for line reports in the standalone driver. The driver rejects explicit `--timing` distances when the file contains `timingFromFirstPoint`. If you supply a pit layout, check its distances from green after a change to the map. Check the timing lines against your measurements. The reader cannot confirm the first point or the fractions against the game.

## Command line

In a source build, either Windows app can select a file at startup. Use one of the commands below. Select **Start race** to read the file.

```powershell
& ".\Server Bots.exe" --offline --map ".\tracks\example.json"
.\offline-race.exe --map ".\tracks\example.json"
.\offline-race.exe --map ".\tracks\misano-raceline.csv"
```

To check a complete race without opening a window, run the command below in PowerShell. For the desktop app, use `".\Server Bots.exe"` and replace `--self-test` with `--offline-self-test`. Exit code 0 indicates a successful test. Code 1 indicates a failed test. Code 2 indicates an argument error.

```powershell
$p = Start-Process -FilePath .\offline-race.exe -ArgumentList '--self-test --map ".\tracks\example.json"' -WindowStyle Hidden -Wait -PassThru
$p.ExitCode
```

For the [two-car example](assigned-driver.md#drive-two-cars), replace `--field` with `--field --map "tracks/example.json"` or `--field --map "tracks/misano-raceline.csv"`. The standalone driver reads one map per process. Send commands on standard input. The timing distances start at the generated green signal. Do not combine explicit timing distances with sector fractions. Do not use a 400 Hz recording and a map in the same command.

## Local test coverage

A local test used 25 separate outlines. For each layout the test checked all 24 cars in the last 100 m of formation. Each car stayed between 69.8 and 70 km/h. All 24 cars completed two valid laps on each layout. These results apply to the offline simulator. They do not verify an in-game start, pit exit or lap time.

| A–H | I–L | M–N | O–S | S–Z |
| --- | --- | --- | --- | --- |
| Barcelona | Imola | Misano | Oulton Park | Spa-Francorchamps |
| Brands Hatch | Indianapolis | Monza | Paul Ricard | Suzuka |
| Circuit of the Americas | Kyalami | Mount Panorama | Red Bull Ring | Valencia |
| Donington Park | Laguna Seca | Nürburgring GP | Silverstone | Watkins Glen |
| Hungaroring | | Nürburgring 24h | Snetterton | Zandvoort |
| | | | | Zolder |

No track files are included. Keep your input files outside the repository. The source tests use synthetic tracks.
