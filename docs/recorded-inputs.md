# Compare a recorded drive with the Rust model

Run these offline commands from `simulator` with stable Rust. Keep recordings outside the repository. They may contain personal information.

## Choose a window

The reader requires ten channels from one 55-channel MoTeC LD layout.

| Rate | Channels |
| --- | --- |
| 60 Hz | Throttle, brake, clutch, steering wheel angle in degrees, speed in m/s and engine rpm |
| 20 Hz | Gear, lateral acceleration, longitudinal acceleration and yaw rate (`ROTY` in rad/s) |

```powershell
$run = "<run.ld>"
cargo run --release --locked --offline --example inspect_run -- $run
cargo run --release --locked --offline --example corner_response -- $run
```

`inspect_run` looks for straight and turning intervals at 12 m/s or faster with a steady gear and released clutch. It checks the scale of `G_LON` against speed changes on straights.

`corner_response` estimates steering ratios by speed. It assumes a 2.8 m wheelbase and `G_LAT` in g. Tire and chassis response affect the estimate. Matching sensor signs cannot establish which direction is left.

## Run the comparison

```text
server-bots-sim measure <run.ld> <first> <last> <signed-ratio> [gear-run.ld] [--pit-limit-until <frame>]
```

Replace the example values with an inclusive pair of zero-based 60 Hz indices from `inspect_run`. Both must be divisible by three and at least 60 frames apart. Start within 3° of center for 0.1 s. Select an interval with the clutch released (0 to 1%) and gears 1 to 6.

```powershell
$first = 600
$last = 780
$ratio = 17
cargo run --release --locked --offline -- measure $run $first $last $ratio
```

Divide steering wheel angle by road-wheel angle to estimate the ratio. Use a magnitude of 1 to 60. Choose a positive sign if left turns give positive steering. Otherwise choose a negative sign. The example assumes 17:1. The model accepts road-wheel angles within ±0.45 radians.

Only initial speed and gear set the starting state. The model steps at 400 Hz, holding throttle, brake and steering between samples. It shifts independently. Later measurements never reset the vehicle.

### Check a pit exit

A driver can hold full throttle at constant speed in the pit lane. The reader has no signal for the pit limiter. Use `--pit-limit-until` to test a 50 km/h [limiter](vehicle-model.md#pit-limiter) on a level road. The report identifies this assumption.

1. Run the comparison without the option. Keep the result.
2. Select the release frame from a separate record of the switch operation, if available. Use an absolute 60 Hz frame number. It must be after the first frame and no later than the last frame.
3. Repeat the command with the option at the end. Keep the same inputs and calibration. Compare the two reports.

```powershell
cargo run --release --locked --offline -- measure $run 600 780 17 --pit-limit-until 720
```

This example limits the throttle for two seconds. The first step at or after frame 720 uses the normal throttle input. Specify 780 to keep the limiter active for all three seconds.

If you do not know the release frame, label the result as a test of an assumption. A small error does not confirm that the driver used the limiter. The `compare_runs` example keeps all windows under its usual selection rules. It applies no limiter.

### Use a separate calibration

By default the model uses generic gear ratios and a fixed upshift speed. For calibration, append a separate recording from the same car and setup. Select a run with steady acceleration in gears 1 to 6. If the driver never selected sixth gear, read the limits below. The `measure` command rejects a calibration file that contains the exact test speed sequence.

Each measured gear needs at least five separate intervals of 200 ms. Gear readings must agree during each interval and for 100 ms on both sides. The median relative deviation of the ratios must be at most 2%. At least 80% must be within 5% of the median.

The normal search checks fixed intervals. If this search fails in first gear, the tool checks for full acceleration. Each interval must start at 20 m/s or more. Use at least 90% throttle throughout. The search advances 50 ms after a rejection and 200 ms after a match. The same count and stability checks apply. Every first gear ratio from the normal search must be within 10% of this estimate.

If the file contains no sixth gear sample, the tool requires valid estimates for all five lower gears. It uses the [model spacing](vehicle-model.md#measured-gearing-for-a-field) for sixth gear. The output identifies this ratio. Do not use this result to validate sixth gear. Even one sixth gear sample disables this option. Use a different recording if the data for that gear are insufficient.

The tool estimates the upshift speed from shifts at 90% throttle or more in the calibration run. Throttle must stay at this level for the preceding 200 ms and through the first sample in the new gear. The tool needs at least five usable shifts and agreement across at least two gear pairs. The model accepts a shift speed from 6,000 to 8,300 rpm. If the estimate fails, the tool keeps the calibrated ratios and reports that it uses the default upshift speed.

## Check the braking estimate

Use the same calibration drive for the ratios and the braking estimate. The app compares engine speed with the speed from the gear ratio and road speed. It uses separate groups of nine samples at 60 Hz. The gear must stay constant for 100 ms before and after each group and through the group.

Use at least 85% brake travel with the clutch released. Keep the steering wheel within 15° of the centre. The reader requires 15 to 100 m/s, 2,500 to 8,500 rpm and an average deceleration of 5 to 25 m/s². A change above 0.6 m/s between samples excludes the group.

The reader takes the median fractional reduction in each group. It needs at least ten groups. The median of these values must be from 2% to 16%. At least 75% of the groups must be within four percentage points of this value. At least two gears must each supply three such groups.

The command shows the [maximum reduction](vehicle-model.md#engine-speed-under-braking) that the model uses. If the check fails, the model keeps the estimated ratios and uses no reduction. A recording with no braking data can still supply the ratios.

## Check the wheel speeds

The calibration can also use `WHEEL_SPEED_LF`, `WHEEL_SPEED_RF`, `WHEEL_SPEED_LR` and `WHEEL_SPEED_RR`. All four channels must give speed in m/s at 200 Hz. The four sample counts must agree. The duration must agree with the gear channel within 50 ms.

The reader uses separate 150 ms intervals with a constant gear for 100 ms before and after each interval. Keep the speed between 20 and 100 m/s. The speed difference between two successive vehicle samples must not exceed 0.6 m/s. Keep the clutch released and the steering wheel within 12° of the centre. The reader compares 27 wheel samples with the vehicle speed. It uses linear interpolation between the nine samples at 60 Hz. It rejects the interval if a wheel speed differs from the interpolated speed by more than 35%. It takes the median of the relative differences for each wheel. The two wheels on each axle must agree within five percentage points.

- For the front and rear brake estimates, use at least 85% brake travel and a deceleration of 5 to 25 m/s². The median reduction for each axle must be from 1% to 12%.
- For the rear drive estimate, use at least 95% throttle, at most 2% brake travel and an acceleration of 0.8 to 11 m/s². Each front wheel speed must agree with vehicle speed within 2%. The reader estimates the drive force and rear load for a level road. It divides the relative increase in rear wheel speed by the ratio of drive force to rear load. The median result must be from 1% to 8%.

Each estimate needs at least ten intervals. At least 75% must agree with the median within four percentage points for braking or two for acceleration. At least two gears must each supply three intervals that agree. A missing channel or a failed estimate gives free rolling on both axles. A valid gear calibration stays available.

### Estimate the rear speed difference in a turn

The reader can also estimate how the two rear wheel speeds differ under power. This estimate is optional. It requires the three estimates above.

1. Use the same time intervals, gear, speed, clutch and speed step limits as above. Do not apply the 12° steering limit. Require at least 80% throttle and at most 2% brake travel throughout the interval.
2. Use the median of the three yaw rates. The magnitude must be from 0.18 to 1 rad/s. The range must not exceed 0.1 rad/s. The product of the magnitude and the middle vehicle speed must be at least 5 m/s².
3. Keep the 27 wheel speeds on each channel within 85% to 125% of the middle vehicle speed. For each axle, subtract the left speed from the right speed at each instant. Divide the median difference by the median yaw rate. Require a front result from 0.8 to 3.5 m to confirm the order of the wheels.
4. Check positive and negative yaw rates separately. Each direction needs at least ten intervals. At least 75% of the rear results must be negative. The median must be from −2.4 to −0.1 m. At least 75% must agree with the median within 1.5 m. At least two gears must each supply three results that agree.
5. If the two medians differ by at most 1 m, use their mean. Otherwise keep the same drive factor for both wheels. A missing turn estimate does not cancel a valid axle calibration.

The output shows the [wheel response](vehicle-model.md#wheel-rotation-under-load) or the free rolling message. The comparison table still gives errors for the vehicle and engine. It does not compare the four wheel speeds.

## Compare several runs

Use one calibration run and one or more independent test runs. Replace the file names and signed steering ratio with your values.

```powershell
$gearRun = "<gear-run.ld>"
$testRuns = @("<test-1.ld>", "<test-2.ld>")
cargo build --release --locked --offline --example compare_runs
& .\target\release\examples\compare_runs.exe 17 $gearRun @testRuns
```

`compare_runs` tests the default model and the calibrated model on the same three-second windows. It checks possible starts every three frames at 60 Hz. Each window must pass the `measure` checks. Speed must stay at or above 12 m/s and change by at most 0.6 m/s per frame. For the first 0.1 s, steering must stay within ±3° and `G_LAT` within ±0.15 g.

After each valid window, the search advances 183 frames from its start. This keeps the windows separate, even if the tool excludes a duplicate. The tool excludes exact matches of all 181 speed samples in the calibration run or a previously selected window. This check can miss partial overlaps.

The tool groups windows by the 180 applied control samples. A window can occur in several groups.

| Group | Condition |
| --- | --- |
| Turn | Steering wheel angle reaches at least 12° in either direction for 12 or more samples. |
| Braking | Brake input reaches 5% or more. |
| Both pedals | Both inputs reach at least 5% in the same sample. |
| Both ≥1 s | Both inputs reach at least 5% in 60 or more samples. The samples can be separate. |
| Steady acceleration | Throttle stays at or above 90%, brake at or below 2% and steering within ±5°. |

## Read the errors

The tool interpolates simulated speed and rpm to 60 Hz. Distance error integrates model speed minus recorded speed.

The tool compares yaw rate and gear at the end of each 50 ms interval. It skips the initial sample and includes the final sample. It assumes `ROTY` and steering use the same sign convention. A negative steering ratio reverses the recorded yaw rate sign.

Lateral error uses interior 20 Hz samples. It assumes `G_LAT` shares the steering sign and uses 9.81 m/s² per g. The longitudinal check cannot verify this. RMS summarizes typical error. Peak gives the largest absolute error.
