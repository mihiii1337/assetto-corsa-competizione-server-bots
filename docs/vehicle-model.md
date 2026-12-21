# Offline GT vehicle model

The [Rust model](../simulator/src/dynamics.rs) represents a rear-wheel-drive car on dry pavement with one tire per axle. It starts at rest facing +X. Positive Y and positive steering point left in the simulation plane. Units are metres, seconds, kilograms, radians and newtons, with engine speed in rpm. The steps below describe level ground.

## One 400 Hz step

1. Limit the pedals to [0, 1] and steering to ±0.45 rad. Let `c` be forward speed divided by 10 m/s, limited to [0, 1]. At speed, the two pedals can act together. Near rest or above 90% brake travel, reduce throttle by the fraction `max(brake × (1 − c), 10 × brake − 9)`.
2. Multiply engine torque by the overall ratio and 0.85 efficiency. Divide by the 0.33 m wheel radius to get rear drive force. The brake request is `1.65mg × brake`. The front receives 68%. The rear also receives a closed-throttle drag request of `0.16mg × c × (1 − effective throttle)`. Each shift interrupts drive and closed-throttle drag for 80 ms.
3. At speed `v`, dynamic pressure is `q = 0.5 × 1.225 × v²`. Total normal load is `mg + 3.5q`, with `m = 1390 kg` and `g = 9.81 m/s²`. Front load is `(1.35mg − 0.36m·a_prev) / 2.80 + 0.45 × 3.5q`, bounded to 5–95% of total load. The previous step supplies longitudinal acceleration.
4. In each wheel frame, request `Fy = −C × atan2(vy, max(|vx|, 1.5))`. Front and rear stiffnesses are 120 and 165 kN/rad. For axle load `L`, limit combined force to `1.55L` at the front and `1.70L` at the rear. During forward braking, reserve lateral grip first. Limit the remaining braking force to at most `max(0, 1.38L − 0.44Fy²/L)`.
5. Rotate forces into body axes. Subtract drag of `1.05q` and rolling resistance of `0.014mg`. Integrate acceleration `ΣF / m` and yaw acceleration `(1.45Fy_front − 1.35Fy_rear) / 2300`. Advance position and heading with midpoint velocities, rotate velocity into the new body frame, then update rpm.

## Road grade

For a [recorded circuit](../simulator/README.md#run-a-race-on-a-closed-circuit), X and Z define the horizontal path. The simulator estimates height from the recorded Y positions. It samples the slope at each car's distance along the centre line. Both lanes use the same profile. The profile repeats after each lap.

Let `s` be rise divided by horizontal distance. The component of weight normal to the road is `W = mg / sqrt(1 + s²)`. Use `W` in place of `mg` for the static axle loads and rolling resistance. Subtract `W × s` from the forward force. Gravity acts through the centre of mass. Exclude its forward component from the acceleration used for load transfer. Near rest, the brakes can hold the car if enough brake force remains.

During formation the driver adjusts the throttle for the slope. On a 20% descent the driver starts to brake 0.02 m/s below the limit. The speed check still stops the run if a car exceeds 70 km/h.

This is a longitudinal approximation. The car moves in the horizontal plane. The model does not calculate pitch, banking, vertical acceleration or suspension motion. Distances and timing gates still use horizontal coordinates. The [slope tests](../simulator/tests/road_grade.rs) use a tilted oval to check grid hold, launch, formation speed and timing.

## Pit limiter

The [offline comparison](recorded-inputs.md#check-a-pit-exit) can use `Vehicle::step_pit_limited` on a level road. The method limits the throttle for one step. It uses the speed of the simulated car.

The maximum throttle decreases linearly from full travel at 47.3 km/h to zero at 50 km/h. The width of this range is an estimate. The limiter never increases a pedal input. It does not change the steering or apply the brakes. If the car enters above the limit, the model must slow down through the usual forces.

The standard vehicle step and the pit driver keep their usual speed controls.

## Automatic shifts

The default upshift threshold is 7,900 rpm. A [separate drive](recorded-inputs.md) can supply a threshold from 6,000 to 8,300 rpm, inclusive. The model requests an upshift when engine speed exceeds the threshold.

Torque starts to fade at 8,000 rpm or at the upshift threshold, whichever is higher. The model reduces the torque multiplier from 1 to 0 over the next 300 rpm. For example, a threshold of 8,300 rpm gives zero drive torque at 8,600 rpm.

Above 10% brake input, an upshift requires positive acceleration on the previous step and more effective throttle than brake. This restriction ends when engine speed exceeds the speed at which torque starts to fade.

The model requests a lower gear below 4,800 rpm. It can also request one above 10% brake input when deceleration exceeds 0.5 m/s². With the default model, the lower gear must leave at least 400 rpm below the upshift threshold. The recording gives the engaged gear. It does not give the driver's shift command.

### Measured gearing for a field

The [circuit app](circuit-sessions.md#use-local-gearing) can apply the estimates from one recording to all cars. The driver sets the ratios at rest before the first step. The [pit tests and grid tests](../simulator/tests/calibrated_gearing.rs) compare rpm with the forward speed in the vehicle frame. They also check a late arrival and the shift threshold with and without full throttle data.

The effective ratios include the final drive and the assumed wheel radius. A different tyre or wheel slip can change the estimate. The calibration keeps the same vehicle mass and tyre model.

If the recording gives valid ratios for gears 1 to 5 and contains no sixth gear samples, the model supplies the sixth gear ratio. It multiplies the measured fifth gear ratio by `3.70 / 4.30`, the ratio of the two default values. If the recording contains sixth gear samples, the calibration requires a valid estimate for that gear.

### Engine speed under braking

A [separate calibration drive](recorded-inputs.md#check-the-braking-estimate) can supply one more estimate. It gives the reduction in engine speed relative to the speed from the gear ratio. The model limits this estimate to 6%. The estimate can include tyre slip, a change in rolling radius or a difference between the speed channels. It does not give the speed of each wheel.

For rear longitudinal force `F` and rear normal load `L`, multiply the estimate by `clamp(−F / (1.38L), 0, 1) × c`. Use the force after the tyre limits. The force can include engine braking. Positive drive force gives zero reduction. This calculation does not reduce the brake request.

The next step uses this reduction for a downshift under braking. Keep a margin of 400 rpm with the reduction. For brake release, use the total speed plus the possible speed gain on a 20% descent for the full shift. Keep a margin of 50 rpm at this speed with no reduction. During this downshift, the engine speed moves from the previous speed to the new target in 80 ms. The target follows the vehicle speed at each step. Other shifts keep the usual response.

## Reproduce the grip estimate

From the repository root, substitute your local [position CSV](../simulator/README.md) for the filename.

```sh
cargo run --offline --locked --manifest-path simulator/Cargo.toml --example envelope -- positions.csv
```

The [estimator](../simulator/examples/envelope.rs) reports 150 ms acceleration bins separately. Its final calculation uses centered differences at ±100 ms, horizontal speed ≥10 m/s and vertical Y for grade. It estimates combined demand as

```text
hypot(a_lateral, a_forward + 0.014g + q/m + g × grade) / (g + 3.5q/m)
```

For the 150 s Misano #76 trace, sorted index `floor(0.99 × (n − 1))` gave 1.69529427 across 57,324 windows. This motivated the original 1.70 estimate. The calculation above keeps the original 1.0 m² drag area for comparison. The current model uses a lower front limit to reduce excess yaw in recorded turns. These are working estimates. Positions alone cannot isolate tire grip from downforce.

The model omits suspension, individual wheel dynamics, banking and vertical motion. The [path controller](../simulator/src/guidance.rs) uses known geometry and observed pace. Following a line cannot establish equal responses to identical driver inputs. Use the [recording procedure](recorded-inputs.md) to test measured inputs.

## Wheel rotation under load

For free rolling, use a wheel radius of 0.33 m. The wheel centres on each axle are 1.6 m apart. The front wheels use the same steering angle. The rear wheels stay parallel to the centre line of the car.

1. Calculate the movement of each wheel centre during one step. Include the effect of the change in heading.
2. Use the mean heading during the step. For the two front wheels, add the steering angle that the vehicle used for that step.
3. Take the component of the movement along each wheel. Divide this distance by the radius to get the angle in radians. Movement in reverse gives a negative angle. A slide at right angles to the wheel gives zero rotation.

For the speed codes, use the current heading and the velocity at each wheel centre. Project the velocity along the wheel in the same way. The direction of each wheel affects its rotation even if the calibration is absent.

A [local drive](recorded-inputs.md#check-the-wheel-speeds) can supply three estimates. Use one reduction for the front axle and one for the rear axle during braking. Use one increase for the rear axle during acceleration.

1. Divide the longitudinal force at each axle by its normal load. Use the force in the wheel frame after the tyre limits. Call the result `f`.
2. For a negative value of `f`, multiply the brake estimate for the axle by `min(1, −f / 1.38)`. For a positive value at the rear, multiply the drive estimate by `f`. Limit this increase to 10%.
3. Multiply the change by the coupling factor `c` from step 1 of the vehicle model. This reduces the change below 10 m/s. It gives free rolling at rest and in reverse.
4. Apply the same initial percentage to both wheels on the axle. Use it for the angle increment of each wheel and for the speed codes in the motion update.

### Rear wheels under power in a turn

With a [turn estimate](recorded-inputs.md#estimate-the-rear-speed-difference-in-a-turn), the inner rear wheel can turn faster than the outer wheel. The estimate is a speed difference divided by the yaw rate. It has units of metres. It does not change the wheel positions.

Let `L` and `R` be the left and right rear values for free rolling. Let `f` be the rear drive factor. Start with `fL` and `fR`. Apply the next steps only for positive values of both wheels and a factor above 1 and below 1.10.

1. Calculate `(R − L) × (f − estimate / 1.6 m) / 2`.
2. Multiply the result by three weights. Each weight increases linearly from zero to one inside its range. The ranges are 40% to 80% throttle, 12 to 20 m/s forward speed and 2 to 5 m/s² for forward speed times the magnitude of the yaw rate. Use zero below each range and one above it.
3. Add the result to the left wheel and subtract it from the right wheel. Limit the same amount on both sides so that each wheel stays between 100% and 110% of its free rolling value. This keeps the mean rear speed constant for the same axle response.

The estimates affect the wheel output only. The model does not use them for grip, braking distance, engine speed or gear selection. It cannot simulate an individual wheel lock, a spinning tyre at rest or the response of an anti-lock brake system.

## Engine stop and restart

The caller can stop the engine with `Vehicle::stall`. The car keeps its position and velocity. A stopped engine supplies no drive force or engine braking. The wheel brakes, air drag and rolling resistance still act on the car.

`Field::step` starts a stopped engine when the vehicle is stationary, the driver applies throttle and the brake is off. The starter turns the engine for 160 ticks (400 ms). Engine speed increases to idle. The engine can supply torque on the next tick. The field counts one start for this sequence. A vehicle step outside the field does not request a start.

## Vehicle contact

The [vehicle field](../simulator/src/field.rs) can contain one to 24 vehicles. Each vehicle has a 4.8 m by 2.0 m rectangular body. These dimensions are model assumptions.

The [contact solver](../simulator/src/contact.rs) tests four axes for separation. It finds the normal to the contact plane and the point of contact. An impact away from the centre can change the yaw rate. An isolated pair must overlap to cause a contact. A gap or an exact touch is not sufficient.

The [field solver](../simulator/src/field/impact.rs) uses the positions and motion of the cars to set the order of the calculations. It first corrects the positions. A correction can push another car against a wall or into a third car. The solver checks for these new contacts before it changes the velocities. It then adjusts the total impulse for each pair. It uses the initial closing speed to calculate the rebound. Above 0.5 m/s the target separation speed is 10% of that closing speed. At lower speeds and at 0.5 m/s the target is zero.

The solver keeps all overlaps from the initial check. A new contact can occur during position correction and disappear before that correction ends. The solver checks all four axes again for each new contact. If the final gap exceeds 0.000000001 m on any axis, the solver excludes that contact from the impulse calculation and the report.

Each step permits up to 128 passes for position and 128 for velocity. The field reports each contact pair once. Each report uses the original input indices and the total normal impulse. The field keeps the reports for one step.

The model has no tangential friction. A fast object can pass through a thin obstacle between checks. A long chain of impacts can need more steps to remove the overlap. If the walls are too close for the cars to fit, the solver cannot remove all overlap.

Run `server-bots-sim.exe impact-test` to check two simultaneous impacts in different input orders. The [group tests](../simulator/tests/group_contacts.rs) also check a four-car chain and collisions at an angle.
