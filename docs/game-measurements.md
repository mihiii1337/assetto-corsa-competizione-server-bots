# Measure a circuit for Game Engine

Use this checklist for one layout at a time. **Native Engine** has measurements for 25 layouts. **Game Engine** has a reference profile for Misano and an experimental profile for Nürburgring GP. The launcher can check a profile. It cannot build a scene from a drive or a saved session.

## Prepare the field

- [ ] Record the layout ID, game version, car models, weather and track conditions. Keep all recordings, saves and profiles outside Git.
- [ ] Use a licensed installation. Let the loader read the installed racing line in place. Do not copy game files, meshes or material data into the survey.
- [ ] Start an offline weekend with one player and 24 AI drivers. Keep the same field for qualifying and the race.

## Measure the road and pits

- [ ] Check the existing [height and sector measurements](local-outlines.md) and [pit positions](measured-pits.md). Mark estimated points for a second check.
- [ ] Record separate passes near both edges and through the centre. Include kerbs, pit entry, the lane, each box and the exit. Use metres and one coordinate system. Record ground contact positions where available. A car's body height alone cannot give the road height.
- [ ] Measure the slope across the road, surface boundaries, braking points, speed limit lines and merge point. Build a mesh from the survey points. Check heights and slopes against a separate drive.

## Record the field and timing

- [ ] Make three qualifying saves. Record the session start, the cars in their boxes and the field on track. Keep matching H, P, R and U files for each save. Match each car to its driver and box.
- [ ] Check the last valid splits across the moving field in **one** save. Require one consistent position for each gate, with `0 < S1 < S2 < finish <= 1`. Use the measured finish even if it comes before the end of the racing line. If a gate is missing, save again when the cars are farther apart.
- [ ] Keep the race H, P and R files with the qualifying order. Record all 25 starting positions, row sides, stopped vehicle states, formation changes and release point.

## Check the recorded start

Use `mode` for a measured driver mode. Use `gridSlot` and `gridSide` together for each AI car in the first formation sample. Do not mix those values with the older fields for the same car. Keep the original position for each car. If the grid crosses position zero, the next car can have a higher position value. The check uses the qualifying order and requires the grid to occupy less than half a lap.

Set the test path as described in [BUILDING.md](../BUILDING.md#check-the-installed-circuits). Select the race folder and the circuit ID.

```powershell
$env:ACC_BOT_TEST_RACE = 'D:\Local\profiles\spa\race-start'
$env:ACC_BOT_TEST_CIRCUIT = 'spa'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib check_recorded_start -- --ignored --nocapture
```

This test checks the recorded order, sides, driver modes and start sequence. It does not check the road surface or run a car.

## Check before you claim support

- [ ] Check the [profile inputs](gp-profile.md#required-local-data) and file hashes. The loader also needs surface properties, racing line and pit route metadata, a pit search grid, braking factors, environment values and vehicle model records. Leave the layout unverified if an input has no independent source.
- [ ] Restart the app. Run the offline check with 24 drivers. Check every pit and grid position for wheel contact and clearance.
- [ ] Test pit departure, a timed lap, formation, race start, a full race lap and pit return. Verify that the three sector times add up to the lap time. Record which tests passed. Report server tests separately.
