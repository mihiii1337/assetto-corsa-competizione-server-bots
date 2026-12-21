# Assetto Corsa Competizione Server Bots

A Windows desktop app by [mihiii1337](https://github.com/mihiii1337) for adding AI drivers to private Assetto Corsa Competizione sessions. Each bot joins as a separate participant. The server assigns its pit box and grid position. You can add and remove drivers while the session runs.

> [!WARNING]
> **Do not run bots on a server registered with the public lobby.** The server can report valid bot laps to the lobby even when the bots connect over LAN.
>
> As the operator, you are responsible for checking that registration is off before starting bots. The app does not check lobby registration or block connections based on it. On ACCD, verify that the active `cfg/configuration.json` has `"registerToLobby": 0`.

**[Download Preview 9](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/releases/tag/v0.1.0-preview.9)** · [Build from source](BUILDING.md) · [Known issues](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues)

| Test | Download | First step after extraction |
| --- | --- | --- |
| Watch 24 cars in the Windows app | `Server-Bots-0.1.0-preview.9-windows-x64.zip` | Open **Server Bots.exe** and select **Offline race**. |
| Check a timed finish on Windows | `Standalone-Driver-0.1.0-preview.9-windows-x64.zip` | Open **Run finish.cmd**. The test uses Windows PowerShell. |
| Check a timed finish on Linux | `Standalone-Driver-0.1.0-preview.9-linux-x64.tar.gz` | Open a terminal in the extracted folder. Run `./driver --field < finish.jsonl \| tail -n 1`. |

Extract each package into a separate folder. Keep the desktop app and its `engine` folder together. The app needs Windows x64, DirectX 12 and the Microsoft Visual C++ v14 x64 runtime. The Linux driver needs x86-64, glibc 2.35 or later and `libgcc_s.so.1`. All three offline tests work without a game installation or a server.

> [!IMPORTANT]
> **Session garage profiles require a prepared profile and a matching local scene cache.** Preview 9 needs Misano. A source build also accepts an experimental [Nürburgring GP profile](docs/gp-profile.md). The app cannot generate these files on a fresh installation. Neither the ZIP nor the source includes game data. See [issue #5](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues/5) for first-run setup progress.

## Offline race

Use **Offline race** in the launcher or [build the separate viewer](BUILDING.md#build-the-offline-race). You need no game, profile, cache or server. The [Rust simulator](simulator/README.md#view-the-race) runs 24 cars. They complete one formation lap and two timed laps.

A change of circuit clears the current race.

| Circuit | How to use it |
| --- | --- |
| **Oval** | The first race starts here. Watch car 23 pass car 21. |
| **Mixed** | Select this tab to start a race on a 2.03 km circuit with left and right turns. All cars have the same speed limits. |
| **Local CSV** | Select **Choose CSV**. Open a [400 Hz position file](simulator/README.md#run-a-race-on-a-closed-circuit). Enter the distance in metres to a point on a straight that the recording crosses twice. Select **Start race**. |
| **Track map** (source build) | Select **Choose map**. Open a [JSON outline or a racing line](docs/local-outlines.md). Select a circuit from the list. Then select **Start race**. |

The local file supplies the road shape. The simulator sets the green signal. A map can supply sector positions. The cars use their own controls. For a 400 Hz recording, the limits are 24 MiB and 400,000 positions. For a JSON outline or a CSV racing line, the limits are 8 MiB and 100,000 points. Use UTF-8 for all files. The viewer keeps the file selection in memory only.

- Select a car on the map or in the standings to see its speed and controls. **Grade** shows the slope in percent. A positive value means uphill. Height is relative to the green signal.
- Press **Space** to pause or resume. Select **1×**, **4×** or **16×** to change playback speed.
- Drag the time bar or select **Grid**, **Green** or **Finish** to pause at that point. **Pass** is available on the oval only.
- Select **Replay** at the finish to watch again. **Stop** clears the race from memory. Select **Start race** to run it again.

Offline races do not connect to a server or send lap times to the lobby. A local circuit uses a road 10 m wide and local test limits. The two built-in circuits are flat. **Local CSV** estimates the road slope from the vertical positions in the file. Use zero for all `y_m` values to test the same path on level ground.

### Control a race from another program

The [standalone driver](docs/assigned-driver.md) accepts grid positions and start times from a local program. It returns each car's position, controls and lap times. The `--field` command can continue past two timed laps. Send more `advance` commands to keep the same cars on the circuit. This mode works offline only.

Build the current source to [run the field in real time](docs/assigned-driver.md#read-replies-in-real-time). The `drive` command runs up to 60 seconds of local driving. It sends a report every 30 ms. The last interval can be shorter. Use `advance` if you supply traffic from another controller. Preview 9 does not include `drive`.

The short test uses **Mixed**. Car 6 wins the race at 61.907 seconds. Car 720 sets the fastest lap and finishes second. The last reply gives the race order at tick 38,001.

For the ten-lap test, open **Run ten laps.cmd** on Windows or run `./driver --field < mixed.jsonl` on Linux. Expect 24 cars and 240 valid laps. On Linux, the driver writes 657 lines of JSON. Read all replies for the individual lap times. You can also [build the driver from source](BUILDING.md#build-the-standalone-driver).

For [practice, qualifying and a race in one process](docs/assigned-driver.md#start-in-the-pits), assign pit boxes first. Supply the race grid separately. Drivers can join or leave during practice and qualifying before the flag. On Windows, open **Run test.cmd** to check all three sessions. For your own tests, you can [set a time limit](docs/assigned-driver.md#set-a-session-finish) and [move the timing lines](docs/assigned-driver.md#read-sector-times-during-a-lap).

Use [a local pit layout](docs/assigned-driver.md#supply-a-pit-layout) to set the box positions and exit paths for a circuit. The [example for Mixed](rust-bridge/examples/mixed-pits.json) has boxes 2, 7 and 24 on the left. Without a layout, the driver uses 24 boxes on the right.

On Windows, the current source can [record pit boxes and estimate a pit exit](docs/local-outlines.md#record-pit-boxes-and-height-on-windows) during single-player practice. Check the estimated path and markers before you use the layout in the offline simulator.

The standalone driver can also [make a shared pit lane from one recorded exit](docs/measured-pits.md). Supply the box positions and four markers. The driver uses the height of the lane and the assigned box for each car. Local practice and qualifying tests used 24 boxes at Misano and Nürburgring GP. The input files stay on your computer.

The standalone driver can [observe cars from a second controller](docs/assigned-driver.md#observe-other-cars). The local drivers check for traffic before leaving the pits, during formation and on the circuit. [Some lane changes can still cause overlap](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues/51). Only the local cars get results.

In a build from the current source, use [motion samples](docs/assigned-driver.md#read-motion-between-commands) to read positions and controls between commands. Use the `traffic` object to exchange observations between two local drivers. Preview 9 does not include this option.

The current source also accepts [race grid and start messages](docs/assigned-driver.md#use-a-server-grid-and-clock) from a local controller. You can test a grid change and a late green signal offline. The standalone driver does not connect to a server.

## Project independence and game dependency

Server Bots is developed independently of ACCD and Assetto Corsa Competizione. Neither the ACCD project nor Kunos Simulazioni is affiliated with or endorses Server Bots.

The Windows preview runs code from `AC2-Win64-Shipping.exe` in your separately installed, licensed copy of the game. The driver uses Unicorn to run the game's AI driving, vehicle physics and network motion encoding routines. This project distributes no game files.

The offline race and Circuit sessions use the independent Rust model. Session garage uses the game driver. See the [runtime dependency map](docs/runtime-dependencies.md) for the remaining work.

## Requirements for Session garage

- Windows x64 with DirectX 12 and Windows Hypervisor Platform enabled.
- A licensed copy of Assetto Corsa Competizione installed on the bot computer. The driver checks for the tested 1.10.4 executable.
- A server you manage, reachable through loopback or a private IPv4 address. Human drivers use their regular game clients.

The Windows package includes its native runtime. No Python installation or Rust toolchain is needed to run it.

## Circuit sessions (source build)

[Build the independent Windows ZIP](BUILDING.md#build-the-independent-windows-app) to use **Circuit Sessions.exe** without Session garage. The executable contains the Rust driver and the offline viewer. The package has no game adapter, external worker or Unicorn library. You need local circuit measurements for a server session. You can [import practice measurements from a local file](docs/circuit-sessions.md#import-a-practice-file) in **Circuit sessions** or with the standalone driver. The import needs no game or server. You can also record a live practice session with the game on Windows.

Use [local gearing](docs/circuit-sessions.md#use-local-gearing) with a recording that has valid measurements for gears 1–5. If you never selected sixth gear, the app shows **Model 6th**. It calculates the sixth gear ratio from the measured fifth gear ratio and the default spacing between the two gears. If you selected sixth gear, the app rejects insufficient or unstable data for that gear.

If enough samples agree, the app can also estimate the shift speed and the reduction in engine speed under braking. These settings apply to the independent driver and the offline race in the same app. No recording is necessary for the default transmission.

Use [Circuit sessions](docs/circuit-sessions.md) to test the independent Rust driver on a private server. Select a circuit, a folder with local measurements and 1 to 24 cars. The server supplies the pit assignments, grid and start signal. Use **Add bot** and **Remove** in open practice or qualifying. Select **Stop bots** to disconnect the group.

This mode does not load the game executable or use a Session garage profile. It uses an experimental driving model. Preview 9 does not include this mode.

With a complete layout, select [Check pit walls…](docs/circuit-sessions.md#check-pit-walls-offline) to test the car body from each pit box to the circuit. Supply your own wall measurements. This offline check needs no server or game.

## Supported tracks

**Circuit recording on Windows.** Build the current source. Select [Record](docs/circuit-sessions.md#record-missing-files-on-windows) in **Circuit sessions**. You can start with an empty folder or supply a racing line. The recorder made all 25 sets from local practice recordings in an empty folder. At Spa, it straightened an estimated line near the boxes. Check the clearance in the game. See the [test limits](docs/circuit-sessions.md#recording-test-limits).

**Circuit sessions · 25/25 circuits tested with local files.** In the [offline practice test](docs/circuit-sessions.md#check-all-25-local-circuits), 24 cars started in the pits on each circuit. Each car completed a valid lap. A [separate test on isolated servers](docs/circuit-sessions.md#compare-the-times-with-the-server-results) used three cars per circuit. The server saved the lap times and sector times for all three cars. The app requires local circuit files. See the [test limits](docs/circuit-sessions.md#test-limits).

**Offline race · 25/25 layouts tested with local outlines.** [Build the current source and select a local map](docs/local-outlines.md). You can use a racing line in CSV format without conversion to JSON. Preview 9 has no map selector. Track files are not included.

The standalone driver can [select local files by server track ID](docs/assigned-driver.md#select-a-local-layout-by-server-id). Offline tests used recorded heights and 24 cars on each of the 25 circuits. The first Spa test used a separate line for 24 boxes. The first Nürburgring 24h test used default sector positions. The circuit tests above used [local measurements](docs/local-outlines.md#measure-sector-positions-on-windows). The tests do not confirm the order of the boxes in the game.

**Height from a recording.** The viewer and the standalone driver can [add height to a racing line](docs/local-outlines.md#add-height-from-a-recorded-drive). Put a matching `<track>-positions.csv` beside `<track>-raceline.csv`. You can also [import road height from a saved replay](docs/local-outlines.md#import-height-from-a-saved-replay) with `driver --import-height track-raceline.csv session.rpy`. Local replay tests covered Indianapolis, Misano, Nürburgring GP and the Red Bull Ring. On Windows, the current source can also [record a lap during single-player practice](docs/local-outlines.md#record-height-during-practice-on-windows). These commands do not create a live profile.

**Session garage · 1/25 layouts in Preview 9.** The current source also has experimental support for Nürburgring GP. Both layouts need local profiles. The total includes DLC.

| Track | Tested on |
| --- | --- |
| Misano World Circuit Marco Simoncelli | ACCD · qualifying, changes to the driver roster and short rolling starts |
| Nürburgring GP (experimental source build) | Private ACCD test with five cars. The server assigned separate pit boxes, saved five valid qualifying laps and set the grid in qualifying order. All five cars completed a short rolling start. |

Compatibility with the official Assetto Corsa Competizione Dedicated Server is a goal. Testing so far has used ACCD.

## Run a session

1. Extract the whole ZIP. Keep the `engine` folder next to `Server Bots.exe`.
2. Launch **Server Bots.exe** and open **Setup & files**. Select `AC2-Win64-Shipping.exe`. In a source build, select the circuit. Select the corresponding profile folder.
3. Select **Check profile**. This checks the local files without joining the server.
4. In **Session garage**, enter the server IPv4 address and game ports. The defaults are TCP 9232 and UDP 9231. Enter the driver join password only if the server requires one.
5. Choose 1–24 bots within the available slots and press **Start bots**. Use **Add driver** or **Remove driver** to adjust the field. **Stop session** disconnects the bots and leaves the game server running.

### Check a lap in the source build

In **Driver roster**, read **Reason and lap position**. The percentage gives the position around the circuit at the first sample that determined the result. The client checks the last measured lap. The server can still reject a time outside the session window.

| Reason | Observation |
| --- | --- |
| Track limits | The car reached a track boundary, or fewer than two loaded tyres were on a legal surface while at least two carried load. |
| Pit surface | The sample included a pit surface. |
| Fewer than two loaded tyres | The sample had too few loaded tyres to confirm track contact. |
| Missing evidence | The client could not verify the sample. |
| Timing gap | More than 20 ms elapsed between samples in simulation time. |

The worker writes the reason, physics tick and track fraction to `lastMeasuredLap.issue` in the car's `status.json` entry. A timing gap also has a duration in milliseconds. Check the entry during the session. A new completed lap replaces it. A new session clears it.

## Files on your PC

The app stores user data under `%LOCALAPPDATA%\ACCD Bot Client\`. Use **Open data folder** to find it. The join password stays in memory.

| Location | Contents |
| --- | --- |
| `settings.json` | Game and profile paths, host, ports, bot count and diagnostic preference |
| `scene-cache\` | Installation-specific Misano scene, also accepted in the profile folder |
| `opponent-models\` | Optional local vehicle references |
| `runs\` | A directory per run with the worker log, session state and optional diagnostics |

If a session fails, select **Open session folder**. Include the app version, game version, session type and steps to reproduce in your report. Remove identifying details from any log excerpts. Keep game files, profiles and server credentials private.

## License

Original project code is available under the [MIT License](LICENSE). This license does not cover the game, user-supplied files or third-party components. The Windows package includes separate notices for its dependencies, including the GPLv2 license for Unicorn Engine. See the [dependency inventory](docs/dependency-inventory.md).
