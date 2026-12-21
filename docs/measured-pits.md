# Make a pit lane for the standalone driver

Use one drive to define the common lane for practice and qualifying. The driver calculates the turn from each assigned box. It uses the measured height along the lane. It calculates the speed and steering for each car at each step.

This procedure requires local measurements. It does not make a live profile or change a server. Keep the measurements outside Git.

## Prepare the files

1. Select [a local circuit](local-outlines.md). Use the same origin, axes and metres for all the files. X and Z give the horizontal position. Y gives the height. For a flat map, use zero for Y. For an elevated map, supply the matching height recording.
2. Measure the position of a parked car in each box. Use the same reference point on the car as in the drive. Keep the slot number with the position. Use each number from 1 to 24 at most once.
3. Record one forward drive along the common lane and onto the racing line. Save a CSV file with the header `tick,x_m,y_m,z_m`. Start at tick 0. Supply one row for each step at 400 Hz. Use at most 400,000 positions and 24 MiB. In the selected section, the horizontal step and the change in height must each be at most 0.30 m.
4. Make a JSON file with the box positions and four ticks. The example shows the format only. Replace the values with your measurements.

```json
{
  "boxes": [
    {"slot": 19, "position": [140.0, 1.0, -230.0]}
  ],
  "speedLimitKmh": 50,
  "startTick": 800,
  "limitEndTick": 5600,
  "yieldTick": 7200,
  "joinTick": 10400,
  "extendBackM": 0
}
```

| Field | Selection |
| --- | --- |
| `startTick` | Select a point on the common lane after the car completes its turn out of the box. |
| `limitEndTick` | Select the point where the entire car can leave the speed limit. Allow at least 20 m from the start tick. |
| `yieldTick` | Select a point where a car can wait for traffic. Allow at least 30 m after the limit. |
| `joinTick` | Select a point on the racing line at least 50 m after the yield point. Follow the direction of the circuit. |
| `extendBackM` | If necessary, extend the lane back to include earlier boxes. Use this option only on a straight with a constant slope. The driver uses the first 20 m to calculate the direction. The default is 0 m. The maximum is 250 m. |

Supply the local speed limit of 50 or 60 km/h. Check the markers against the circuit. The driver cannot identify a speed limit sign or a wall. Use UTF-8 without a byte order mark. The maximum JSON file size is 8 MiB.

## Start a test

```powershell
driver --field --map track-raceline.csv --pit-drive drive.csv markers.json --timing default --motion 12
```

The driver makes points at intervals of approximately 2 m. It retains the limit, yield and join points. Before it reads commands, it checks the positions of the parked cars and tests each departure without traffic. If a check fails, correct the specified position or marker and start the driver again.

Send [field commands](assigned-driver.md#supply-a-pit-layout) to the standard input. Use a listed slot in each `pits` or `join` command. The driver rejects an unlisted slot. The order of the boxes in the file does not set the order of the cars.

Check the initial X, Y and Z in the motion samples. Check the speed during the `pit` stage. The stage changes to `outLap` at the end of the speed limit. Until the car joins the circuit, `stationM` is the circuit station at the join minus the remaining path distance. Use the lap records for timing.

## Use lane points instead of a drive

If you already have a list of positions, use `driver --field --map track-raceline.csv --pit-lane lane.json --timing default`. Keep `boxes` and `speedLimitKmh`. Remove the four tick fields and `extendBackM`. Add these fields.

- `lane` is a list of 3 to 4096 positions in the format `[x, y, z]`. The last point is the join.
- `limitEnd` is the index of the end of the speed limit. The first index is 0.
- `yieldAt` is the index of the yield point. Put it after the limit and at least 50 m before the join. Allow 30 m to stop after the 18 m departure turn from each box. For a short exit, the driver can start to brake before the speed limit ends. The 30 m minimum between ticks still applies to a drive file.

## Check the geometry

- Keep the lane within one lap. For a recording, keep the selected length and extension together within 8000 m.
- Use a horizontal distance of 0.1 to 6 m between lane points. The maximum grade is 20 percent.
- Keep the lane at least 8 m from the circuit centre up to the yield point, except for the parallel section below. Keep the turn out of each box clear of the circuit and the other boxes.
- Set each box 3.5 to 12 m from the lane. The turn into the lane must fit in 18 m. Its nearest point on the lane must be at least 0.5 m from the start and at least 18 m before the end of the speed limit.
- End the lane within 1.5 m of the circuit line and within 0.5 m of its height. The driver corrects small position differences over the last 15 m. Check the final direction and spacing after this correction.

The driver first checks the standard turn for all boxes. If the clearance check fails, the driver tries a steeper turn for all boxes. This turn moves the car towards the lane earlier. The box positions and the clearance limits stay the same. If both turns fail, the driver rejects the layout.

A layout can pass this check if the cars leave in a specified sequence. If a parked neighbour can block that sequence, the driver tries a third turn. This turn moves the car towards the lane sooner. The driver uses it only if all cars can leave with all other boxes occupied and the layout and driving checks pass. Otherwise, the driver keeps the previous layout. If a car blocks the path, wait until the path is clear.

On a measured lane, the app uses the end of the speed limit as a reference. The next box can keep priority while a local car moves clear. These conditions must apply to the car in front.

- Its box was closer to the marker than the waiting box.
- It is still before the marker and moves forward at 5.5 m/s or faster.
- It has passed the end of its turn by at least 3 m.

Before release, the app checks the full turn. The centre of the car in front must be at least 6 m past the end of the reserved path. If a slow car or a car from the server blocks a box, the app checks the next box.

In a private server session, the app sends position updates while the cars wait in the pits. It waits at least 250 ms before the first departure. A later release time from the server takes priority. The server can send traffic reports late. This delay cannot guarantee that the app has a current position for each car.

### A lane that comes near the circuit twice

The driver can use one parallel section before the final merge. The section must start at least 37 m after the speed limit ends. It must end at least 30 m before the final yield point. The car must go in the same direction as traffic. The path must stay more than 3.75 m from the centre line in this section. The simulator checks the clearance of the car during a trial from each box.

The driver checks external traffic at the first approach and at the final merge. It can stop 7 m before the first approach. The first check uses the position along the circuit, because the two paths can have different lengths.

The checks cannot verify the position of every barrier. Test each box and the merge with traffic before you use a new layout.

## Steering on the measured exit

The driver can correct its lateral distance from the centre of the lane. This helps the car follow a tight turn near the end of the speed limit. The correction moves the steering target. It does not move the car directly.

- Measure the signed distance to the current point on the path along the lateral axis of the car. Limit the distance to ±0.25 m. Multiply the result by its absolute value and divide by 0.25 m. For example, a distance of 0.10 m gives a correction of 0.04 m towards the path.
- Increase the correction from zero to full between 8 and 14 m/s. Use the full correction up to 20 m/s. Decrease it to zero at 25 m/s.
- Start 24 m before the end of the speed limit or 18 m from the box, whichever comes later. This keeps the usual steering for the turn out of the box. The speed limit still applies up to the marker.
- In the next 12 m, decrease the preview distance and increase the correction from zero. Decrease the correction to zero in the last 12 m before the yield point. If these distances overlap, multiply the two factors.

The correction ends at the yield point. The driver continues to use the usual steering preview through the merge. A smaller distance to the path does not confirm wall clearance.

## Check the car body against measured walls

Use [Circuit sessions](circuit-sessions.md#check-pit-walls-offline) or the [standalone driver](../BUILDING.md#build-the-standalone-driver) with local [circuit files](assigned-driver.md#select-a-local-layout-by-server-id). This offline check needs no game, server or profile.

1. Measure each wall face on the pit side. Use the same horizontal X and Z coordinates in metres as the pit lane. Include both sides of the route from the boxes through the merge. Check that the parked cars are on the correct side of each wall.
2. Make a private UTF-8 JSON file. Use the exact circuit ID. Supply 1 to 512 straight segments. Each segment contains two points in the order `[x,z]`. Use a length of at least 1 mm. The absolute value of each coordinate must be at most 100000 m. The file size limit is 128 KiB. The driver does not connect separate segments. Use a common endpoint for adjacent segments. Replace the example coordinates with your measurements.
3. In the app, select **Check pit walls…** and open the file. For the command line, use the command below with the folder that contains the racing line and pit files.

```json
{"track":"spa","segments":[[[0,1],[5,1]],[[5,1],[10,1.5]]]}
```

```text
driver --check-pit-walls spa tracks walls.private.json
```

The driver selects all the available slots in ascending order. It uses the practice release sequence with no external traffic. It checks each 4.8 m by 2.0 m car from rest through the step at which the car joins the circuit. The walls do not change the vehicle motion. The driver stops the test if a car cannot join within 300 s.

The command uses the default gearing. Read the JSON report on standard output. The clock starts at tick 0 and runs at 400 Hz. The report gives these values for each `slot`.

| Field | Meaning |
| --- | --- |
| `sampleGapM` | Smallest horizontal distance in metres between the rotated car rectangle and a supplied segment at a sample. Zero indicates contact or overlap. |
| `segment`, `tick`, `centerXZ` | Segment index from zero, tick and car centre at the first minimum sample. |
| `lowerBoundM` | Conservative minimum gap for the entire exit. Between samples, the check assumes linear motion of the centre and constant rotation along the shorter arc. |
| `boundEndTick` | Last tick of the first interval with the smallest lower bound. This interval can differ from the time of the smallest sample. |
| `joinTick` | First tick on the circuit after the pit route. |

For each step the driver subtracts half the centre travel and half the rotation arc of a corner from the smaller of the two sampled distances. It also subtracts 0.00000001 m for rounding and limits the result to zero.

A zero lower bound gives a failure exit code and a report. If both samples have a positive gap, contact between the samples is possible. An input or simulation error gives a failure exit code without a report.

A positive bound applies only to the supplied segments and this model. Allow for measurement error and differences in car dimensions. The check does not identify missing walls, the inside of a solid barrier, elevation differences or other traffic. Verify the exit in a private session.
