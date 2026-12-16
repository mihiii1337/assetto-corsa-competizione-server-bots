# Drive on a local track outline

Build the [Windows viewer](../BUILDING.md#build-the-offline-race) or the [standalone driver](../BUILDING.md#build-the-standalone-driver) from this source. Preview 9 cannot open track maps.

1. Put your JSON outlines or CSV racing lines in a local folder.
2. In **Offline race**, select **Track map** and **Choose map**.
3. Open a file and select **Start race**. The viewer runs a formation lap and two timed laps with 24 cars.
4. During setup, select a file and then **Start race**. During playback, select a different file in the list to start a new race immediately.

The menu lists maps in alphabetical order. The viewer checks up to 4,096 folder entries. It skips other CSV files and files with the suffix `-segments.json`. It always includes the file that you selected. **Choose map** lets you open a file from a different folder. The viewer does not save your selection.

## Use a racing line without conversion

You can use the [RaceIQ track folder](https://github.com/SpeedHQ/RaceIQ/tree/36a48078628d322c71d3f67674c43171a2329a3a/shared/data/tracks/acc) as local input. The app reads files on your computer. It does not download or change them. Keep the source information and the [license](https://github.com/SpeedHQ/RaceIQ/blob/36a48078628d322c71d3f67674c43171a2329a3a/LICENSE) with the data.

1. Select a file with a name such as `misano-raceline.csv`. Keep the suffix `-raceline.csv`. Use the header `x,z` and one pair of coordinates per line. Use commas between values and a point for decimals.
2. To use sector positions, put `misano-segments.json` in the same folder. Use the same prefix and the suffix `-segments.json`. The reader uses `sectors.s1End` and `sectors.s2End` as fractions from the first point.
3. If the file or the `sectors` key is absent, the reader sets local timing lines. This applies to `nordschleife-raceline.csv` in the linked version. If the sector data is incomplete or invalid, correct the file before you start.

Use **Local CSV** only for a 400 Hz position recording. Use **Track map** for a racing line. Each input file must use UTF-8 and must not exceed 8 MiB.

## Input limits and JSON format

Supply one complete lap in the direction of travel. Use the same origin for all points. The limits below apply to both map formats.

For a JSON outline, use a UTF-8 JSON object. The `points` array contains pairs of horizontal coordinates `[x, z]` in metres. The optional `timingFromFirstPoint` key selects local timing lines. The reader ignores other keys.

- Give 32 to 100,000 points. Keep the file at or below 8 MiB.
- Keep both coordinates between −1,000,000 and 1,000,000 m.
- Keep each gap at or below 25 m. This includes the gap from the last point to the first. You can repeat the first point at the end.
- Use a lap of 500 m to 30 km. The lap must stay within these limits after smoothing.
- Include a straight section for the grid. Check that each timing line crosses the road only once.

The reader samples the path at approximately 1 m intervals. Two moving averages smooth the path across the join. The reader selects the 330 m section with the longest straight line between its ends. It puts the green signal 270 m into this section. The default timing line is 100 m after green. The sector lines are at one third and two thirds of the lap distance from green.

The road is flat and 10 m wide. The file supplies no elevation, walls, pit lanes, grid coordinates or official timing lines. Use [a CSV recording](../simulator/README.md#run-a-race-on-a-closed-circuit) to include elevation. For the standalone driver you can supply a [pit layout](assigned-driver.md#supply-a-pit-layout) and [timing distances](assigned-driver.md#read-sector-times-during-a-lap).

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
