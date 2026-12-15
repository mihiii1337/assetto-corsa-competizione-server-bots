# Offline GT vehicle model

The [Rust model](../simulator/src/dynamics.rs) represents a rear-wheel-drive car on dry, level pavement with one tire per axle. It starts at rest facing +X. Positive Y and positive steering point left. Units are metres, seconds, kilograms, radians and newtons, with engine speed in rpm.

## One 400 Hz step

1. Clamp pedals to [0, 1] and steering to ±0.45 rad. Apply throttle scaled by `1 − brake`. The six-speed automatic cuts torque for 80 ms per shift. Rear drive force is engine torque times overall ratio and 0.91 efficiency divided by the 0.33 m wheel radius. The front receives 68% of braking.
2. At speed `v`, dynamic pressure is `q = 0.5 × 1.225 × v²`. Total normal load is `mg + 3.5q`, with `m = 1390 kg` and `g = 9.81 m/s²`. Front load is `(1.35mg − 0.36m·a_prev) / 2.80 + 0.45 × 3.5q`, bounded to 5–95% of total load. The previous step supplies longitudinal acceleration.
3. In each wheel frame, request `Fy = −C × atan2(vy, max(|vx|, 1.5))`. Front and rear stiffnesses are 140 and 158 kN/rad. Limit combined force to `1.70 × axle load`, reserving lateral force first during braking.
4. Rotate forces into body axes and subtract drag and rolling resistance. Integrate acceleration `ΣF / m` and yaw acceleration `(1.45Fy_front − 1.35Fy_rear) / 2300`. Advance position and heading with midpoint velocities, rotate velocity into the new body frame, then update rpm.

## Reproduce the grip estimate

From the repository root, substitute your local [position CSV](../simulator/README.md) for the filename.

```sh
cargo run --offline --locked --manifest-path simulator/Cargo.toml --example envelope -- positions.csv
```

The [estimator](../simulator/examples/envelope.rs) reports 150 ms acceleration bins separately. Its final calculation uses centered differences at ±100 ms, horizontal speed ≥10 m/s and vertical Y for grade. It estimates combined demand as

```text
hypot(a_lateral, a_forward + 0.014g + q/m + g × grade) / (g + 3.5q/m)
```

For the 150 s Misano #76 trace, sorted index `floor(0.99 × (n − 1))` gave 1.69529427 across 57,324 windows. This motivated 1.70. The 3.5 m² downforce area and other vehicle parameters are assumptions. Positions alone cannot isolate tire grip from downforce.

The model omits suspension, individual wheel dynamics, banking and elevation. The [path controller](../simulator/src/guidance.rs) uses known geometry and observed pace. Following a line cannot establish equal responses to identical driver inputs. Use the [recording procedure](recorded-inputs.md) to test measured inputs.

## Vehicle contact

The [vehicle field](../simulator/src/field.rs) can contain one to 24 vehicles. Each vehicle has a 4.8 m by 2.0 m rectangular body. These dimensions are model assumptions.

The [contact solver](../simulator/src/contact.rs) tests four axes for separation. It applies an impulse only if the contact points move towards each other. It also corrects overlap. An impact away from the center can change the yaw rate. The field keeps the events for one step.

The solver has no tangential friction. It checks each pair once per step. A fast object can pass through a thin obstacle between checks. Multiple contacts can require more steps to remove the overlap.
