# Runtime dependencies and offline checks

The v0.1.1 Windows release includes [25 numeric layouts](../README.md#supported-tracks) in `Server Bots.exe`. **Native Engine** and **Offline race** use these layouts directly. The [build script](../BUILDING.md#build-and-test-the-full-launcher) can compile a local set with `-CircuitFolder`. The default source build has no measured layouts.

The Windows offline viewer and standalone driver can read [local JSON outlines and CSV racing lines](local-outlines.md) with the [same Rust reader](../track_outline.rs). The reader builds a circuit in memory. It can add height to a racing line from a local position recording.

For **Game Engine**, the Windows release includes a minimized reference cache in `Server Bots.exe` for Misano and experimental [Nürburgring GP](gp-profile.md). Select a compatible game installation (tested with 1.10.4). You do not need a separate profile folder. The source repository contains no cache. For a source build, supply your own records. You can [include them in a private build](../BUILDING.md#build-with-local-game-engine-data). The previous C interfaces keep the Misano defaults.

**Game Engine** launches `engine/driver.exe` to run a shared simulation for the connected cars. Here, **host** means the Rust application and its worker. **Game** means routines or data from the user's installed copy of Assetto Corsa Competizione. The checks below are criteria for replacing each dependency. They do not imply that a replacement has passed.

## Independent Windows app

The [circuit app](../rust-client/src/circuit_main.rs) uses [PrivateSession](../rust-client/src/circuits.rs) in the same process. The bridge dependency in the client manifest has no default features. The application does not load the game executable, search for a game installation or start the Game Engine worker. The independent Rust model controls the cars and calculates their motion. The driver still needs a compatible server and local measurements for the selected circuit.

The [standalone importer](circuit-sessions.md#import-a-practice-file) can build the circuit files from local positions and split times. The [command tests](../rust-bridge/tests/import_practice.rs) use synthetic data. The optional **Record** command reads the running game on Windows. The [independent build](../BUILDING.md#build-the-independent-windows-app) contains no circuit files. It keeps the controller settings separate from Game Engine.

## Offline race

The [closed circuit commands](../simulator/README.md#run-a-race-on-a-closed-circuit) run in the Rust simulator. Use the built-in circuit or a local position file. The simulator uses its own road model, driver and clocks. It does not send results to a server.

The [standalone viewer](../rust-client/src/offline_main.rs) and the **Offline race** page use the same [Rust race](../simulator/src/race.rs). The [display](../rust-client/src/offline.rs) uses DirectX 12. A local thread calculates the race. The viewer keeps frames in memory and makes no server connection.

The [standalone build](../BUILDING.md#build-the-offline-race) does not start `driver.exe`. The oval and mixed circuit need no game, private data, Unicorn or Windows Hypervisor Platform. **Local CSV** reads a position file on request. The viewer draws the same single lap that the simulator uses. Each race has its own time limit. These checks do not test live driving or network timing.

## Standalone driver

The [pit assignment reader](assigned-driver.md#read-a-pit-assignment) uses the same server welcome format as the Windows driver. It checks the selected circuit and returns the local car and box. The controller still needs a connection and the geometry for that box.

The [assignment code](../rust-bridge/src/independent/order.rs) can read the [complete order](assigned-driver.md#use-the-complete-order) from a local controller. The [tests](../rust-bridge/tests/ordered_field.rs) compare these positions with explicit slots through release, formation and a timed lap. The controller must supply the order for each session.

The [field command](assigned-driver.md) uses the same [grid reader](../rust-bridge/src/grid.rs) and [session clock](../rust-bridge/src/schedule.rs) as the live driver. A local controller can supply explicit slots and times or [complete message bodies](assigned-driver.md#use-a-server-grid-and-clock). The [worker](../rust-bridge/src/independent.rs) advances the [assigned cars](../simulator/src/race/assigned.rs) together. The standalone build omits the game adapters.

The [race tests](../rust-bridge/tests/server_grid.rs) use synthetic grid and clock messages. A [second test](../rust-bridge/tests/server_partners.rs) uses two controllers with 12 cars each. The drivers must keep the same positions and speeds when they receive the green time during formation. These tests do not cover transport, live traffic or the selection of a circuit.

The [comparison tests](../rust-bridge/src/independent/checks.rs) use the green time from the offline race, reverse the list of cars and check two laps per car. They compare the approach speeds, sector times, finish times and best laps. The two programs share the same vehicle model. These tests check the driver interface and timing. They do not establish agreement with the game.

The [long test](assigned-driver.md#check-the-results) keeps the same 24 cars for a full formation lap and ten timed laps. The [endurance tests](../simulator/tests/endurance.rs) check the motion of each wheel against two separate vehicles. A [passing test](../simulator/src/race/wrap_pass.rs) checks the return to the original lane when the driver starts to reuse the stored road.

The [pit session](assigned-driver.md#start-in-the-pits) uses the same car and wheel samples from the box to the circuit. The [departure tests](../simulator/tests/practice.rs) check the pit speed, a late arrival, traffic at the pit exit and the first timed lap. The caller assigns each box and each race slot. By default, the simulator builds a local pit lane from the centre line.

The optional [pit layout](assigned-driver.md#supply-a-pit-layout) supplies one path per box. The [layout check](../simulator/src/race/closed/practice/layout.rs) makes a trial run for each path. The driver uses the results to check for traffic at the exit. The [command tests](../rust-bridge/tests/pit_layout.rs) use Mixed and a synthetic recording. This mode has no server connection. It cannot read pit positions or walls from a game.

The [traffic input](assigned-driver.md#observe-other-cars) accepts world positions and velocities from another local controller. The [two-controller test](../rust-bridge/tests/shared_circuit.rs) splits the grid by row and exchanges samples every 40 steps. It checks separation at each exchange, the formation speed limit and lap results. The [passing tests](../rust-bridge/tests/external_pass.rs) change the order of the observations, remove a car and block a lane. The [pit tests](../simulator/tests/pit_traffic.rs) check the merge at each step. The driver cannot predict a sudden change in another car's path. The input has no live connection.

The [sector reports](assigned-driver.md#read-sector-times-during-a-lap) use the car centre and the local circuit lines. The driver can report each sector before the lap ends. The [clock tests](../simulator/tests/sector_events.rs) include a brief reversal and a track cut. The [driver tests](../rust-bridge/tests/sector_reports.rs) check a change of session, clock wrap and more than one crossing in a batch. The standalone self-test passes one lap to the shared timing checks in memory. It does not send data to a server.

Both drivers use the [same timing writer](../rust-bridge/src/submission.rs). The standalone [Rust interface](assigned-driver.md#collect-race-times-in-rust) keeps the accepted records for each batch in memory. The [server schedule tests](../rust-bridge/tests/server_timing.rs) check the record order, clock rollover and a change of grid. Acceptance by the writer does not show that a server received or accepted a time.

The [session limits](assigned-driver.md#set-a-session-finish) use the local clock. The [finish tests](../rust-bridge/tests/session_finish.rs) compare the same grid with and without a time limit. They check which cars can complete a lap after the flag. Only the local cars get results. The driver cannot select a winner from cars on another controller.

The [motion samples](assigned-driver.md#read-motion-between-commands) use the same 400 Hz steps as the vehicle model. The [command tests](../rust-bridge/tests/motion_reports.rs) compare intermediate poses and controls with a separate driver. The [height tests](../rust-bridge/tests/motion_height.rs) use a sloped circuit. Two Rust controllers can exchange observations directly.

The [outgoing motion interface](assigned-driver.md#get-outgoing-motion-messages) can encode these samples in Rust. The [tests](../rust-bridge/tests/updates.rs) check the assignments, sequence, time, motion and local lap fraction. The standalone driver does not send the bytes. Game Engine uses the installed game for live motion. Native Engine uses the Rust encoder. Check the lap reference and the estimated wheel and steering values before a live test.

The [relay input](assigned-driver.md#read-server-motion-messages) reads motion messages from a local controller. The [relay tests](../rust-bridge/tests/relay.rs) use synthetic data. They check pit release, formation, time limits and the change of the clock to zero. The controller must select the current reports. This input does not send motion or connect to a server.

## Game Engine

| Boundary and source | Host responsibility and remaining dependency | Offline acceptance check |
| --- | --- | --- |
| [GUI](../rust-client/src/main.rs), [profile](../rust-client/src/profile.rs), [session](../rust-client/src/session.rs) | The launcher owns settings, profile checks, process lifetime and status. The worker reports readiness and failures. | Use a local test worker. Verify start, stop, missing-profile and early-exit feedback. Confirm saved preferences omit the join password. |
| [Installation](../rust-bridge/src/installation.rs), [simulation](../rust-bridge/src/installation/simulator.rs), [CPU](../rust-bridge/src/physics_cpu.rs) | Rust sets up the simulation and schedules its calls. The worker runs installed game code via Unicorn and Windows Hypervisor Platform. | Run the candidate on a machine without the game, Unicorn or WHP. Over 60 seconds of simulated time, count 24,000 ordered steps. Measure elapsed time and worst delay separately. |
| [Scene](../rust-bridge/src/track/scene.rs), [line](../rust-bridge/src/track/line.rs), [checkpoint](../rust-bridge/src/installation/simulator/checkpoint.rs) | The host restores the scene and saved vehicle state from the reference cache or a local profile. The racing line comes from the matching game installation. | Start twice from the same independent fixture. Compare initial wheel positions, road height, heading and first-step state. Reject mismatched geometry before moving. |
| [Garage](../rust-bridge/src/garage.rs), [grid](../rust-bridge/src/installation/simulator/grid.rs), [schedule](../rust-bridge/src/schedule.rs) | The host applies server slot and phase assignments using saved pit and race references. | Feed two different slot orders to the same field. Check each car starts in its assigned box or grid slot, holds until release and stays at or below 70 km/h in the final controlled phase. |
| [Driver](../rust-bridge/src/world/driver.rs), [release](../rust-bridge/src/installation/simulator/worker/release.rs), [recovery](../rust-bridge/src/installation/simulator/worker/recovery.rs) | The host decides when a car may leave and requests a restart after a stall. Game AI controls driving. | Repeat the box 2 exit with closing traffic and a clear lane. Verify the driver yields, merges and clears the wall. Stall two cars and require one restart request per car followed by movement. |
| [Vehicle](../rust-bridge/src/vehicle.rs), [tyres](../rust-bridge/src/world/tyres.rs), [traffic](../rust-bridge/src/installation/simulator/traffic.rs), [events](../rust-bridge/src/events.rs) | Rust maintains participant and contact lists and drains notifications. Game physics advances the bodies and resolves tyre and collision forces. | Compare braking and cornering under identical controls. A near miss must produce zero collision impulse. A glancing impact must change both cars' motion. Hold one car against a wall and check queue growth and step delays across a session change. |
| [Worker](../rust-bridge/src/installation/simulator/worker.rs), [motion](../rust-bridge/src/lib.rs), [peer](../rust-bridge/src/installation/simulator/worker/peer.rs) | The host owns connections, sequencing, timestamps and sending. The game encodes motion from vehicle state. | Send synthetic stationary, forward, turning and braking samples to an in-memory sink. Verify car identity, order, heading, wheel movement and speed against the input samples without opening a connection. |
| [Timing](../rust-bridge/src/installation/simulator/timing.rs), [clock](../rust-bridge/src/clock.rs), [course](../rust-bridge/src/course.rs) | Rust counts crossings and tracks lap validity. Gate positions and wheel-contact samples come from the loaded simulation. | Replay valid, slower, cut and briefly reversing laps. Check sector order, elapsed milliseconds, validity and best time separately. A brief reversal must preserve the running clock and any prior invalidation. |

## What can be tested today

The [race test](../simulator/README.md#check-the-race-results) uses a single field from the grid to the final finish. A second run changes the input order and pauses calls to the clock before the last car finishes. The clock must stop on the same step in both runs.

The [field clock](../simulator/README.md#check-the-field-clock) schedules a complete field at 400 Hz. The delay test compares motion and timing for 24 cars before and after a pause of up to 30 seconds. The optional real-time test measures start delay and calculation time separately. Both tests use a synthetic course and keep the samples in memory.

The [roster test](../simulator/README.md#change-the-cars-during-a-session) removes a car during a timed lap. A new car uses the same slot after 400 steps. The other cars must keep their wheel rotation, sector times and best laps. This check covers changes in memory. It does not test a live connection.

The [session test](offline-timing.md#time-a-field) connects pit departures, motion, road checks and timing for three cars. It compares two input orders through two timed laps. The field clock accepts all samples for a tick together. If any sample fails, all clocks keep their previous values.

The [flat scene check](../simulator/tests/flat_scene.rs) starts the same car twice with a heading of 90 degrees. It checks all four wheel positions and the first step against a separate vehicle. All wheels must be on the road before release. The test plane has a fixed height of zero metres. This check does not cover elevation, suspension or circuit assets.

The [grid test](../simulator/README.md#check-a-race-grid) starts 24 cars on a straight with two different slot orders. It compares the motion of each slot from the three-second hold through the controlled start. The [formation test](../simulator/README.md#drive-a-formation-lap) checks the 70 km/h limit through a full lap and follows all cars for five seconds after green. Both tests use local slot assignments and signals. Neither test verifies a live session change.

The [offline lap clock](offline-timing.md) checks finite lines and wheel positions on a flat test road. It accepts complete laps in sector order. Reversing across the last line and returning preserves the elapsed time and the first invalidation. The test uses local geometry. It cannot establish official track limits or sector positions.

The [ordered pit test](offline-driver.md#release-a-field) runs a synthetic field of 24 cars. It measures the time for a complete offline step and checks each motion sample in memory. Wheel rotation assumes no slip. The test does not check the network format, actual server assignments or a live client.

The [wall test](../simulator/README.md#check-wall-contact-during-a-restart) ends one session under load. It starts a second session with a new field in the same process. The independent simulator keeps the contacts for the current step only. A [unit test](../simulator/src/field.rs) checks that the buffer address and capacity stay constant after the first contact. These checks do not reproduce the event queue in the Game Engine worker.

The [offline Rust driver](offline-driver.md) can leave an assigned box, wait for traffic, start a stalled engine and follow a route. The tests use a synthetic wall and local gates. Tests on private routes do not include the walls of the real circuit. The test results do not resolve the reported live pit incident.

The [offline regression tests](../rust-bridge/src/installation/simulator/worker/offline.rs) for Game Engine still require the game and private Misano references. They cover pit departures, stalls and an optional position trace. See [local prerequisites](../BUILDING.md#optional-integration-tests).

The separate [simulator CLI](../simulator/src/main.rs) runs a [generic planar model](../simulator/src/dynamics.rs) using only the Rust standard library. Its [comparison](../simulator/src/comparison.rs) checks post-step samples under matching controls. [Position traces](../simulator/src/trajectory.rs) instead begin with the initial pose. Align those tick conventions before comparing results. A similar speed curve alone cannot establish agreement on steering, tyre forces, collisions or race behavior. The launcher uses the Rust simulation library directly. It does not start this command-line tool.
