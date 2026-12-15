# Compare a recorded drive with the Rust model

Run these offline commands from `simulator` with stable Rust. Keep recordings outside the repository. They may contain personal information.

## Choose a window

The reader supports one 55-channel MoTeC LD layout.

| Rate | Channels |
| --- | --- |
| 60 Hz | Throttle, brake, clutch, steering wheel angle in degrees, speed in m/s and engine rpm |
| 20 Hz | Gear, lateral acceleration and longitudinal acceleration |

```powershell
$run = "<run.ld>"
cargo run --release --locked --offline --example inspect_run -- $run
cargo run --release --locked --offline --example corner_response -- $run
```

`inspect_run` looks for straight and turning intervals at 12 m/s or faster with a steady gear and released clutch. It checks the scale of `G_LON` against speed changes on straights.

`corner_response` estimates steering ratios by speed. It assumes a 2.8 m wheelbase and `G_LAT` in g. Tire and chassis response affect the estimate. Matching sensor signs cannot establish which direction is left.

## Run the comparison

```text
server-bots-sim measure <run.ld> <first> <last> <signed-ratio> [gear-run.ld]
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

By default the model uses generic gear ratios. To estimate them, append a separate recording from the same car and setup with steady acceleration in all six gears. The tool rejects a calibration file that contains the exact test speed sequence.

## Read the errors

The tool interpolates simulated speed and rpm to 60 Hz and counts gear differences at 20 Hz. Distance error integrates model speed minus recorded speed.

Lateral error uses interior 20 Hz samples. It assumes `G_LAT` shares the steering sign and uses 9.81 m/s² per g. The longitudinal check cannot verify this. RMS summarizes typical error. Peak gives the largest absolute error.
