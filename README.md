# Assetto Corsa Competizione Server Bots

Add AI drivers to a server session or watch an offline race with 24 cars. Each bot connects as a separate driver. The server assigns the pit boxes and the starting grid.

**[Download v0.1.1 for Windows x64](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/releases/download/v0.1.1/Server-Bots-0.1.1-windows-x64.zip)** · [Release notes](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/releases/tag/v0.1.1) · [Build from source](BUILDING.md) · [Known issues](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues)

> [!WARNING]
> **Do not run bots on a server registered with the public lobby.** The server can report valid bot laps to the lobby, even over LAN.
>
> Check the active server configuration before you start the bots. On ACCD, set `"registerToLobby": 0` in `cfg/configuration.json`. The app does not check this setting. You are responsible for server use.

## First start

1. Extract the complete ZIP to a writable folder on Windows x64. Keep `engine` next to `Server Bots.exe`.
2. Open **Server Bots.exe**. Select **Native Engine** on the **Session** page.
3. Select **Change circuit** and choose a circuit. The panel shows its outline and length.
4. Select **Offline race**. The cars start a formation lap. You need no game, profile, server or separate circuit files for this test.

The app requires DirectX 12 and the Visual C++ v14 x64 runtime. You do not need Python or a Rust toolchain to use the ZIP.

## Choose an engine

| Engine | Circuits | Requirements |
| --- | --- | --- |
| **Native Engine** | 25 measured layouts in the Windows release | The independent Rust simulation runs in the app. No game installation or setup is necessary. |
| **Game Engine** | Misano and experimental Nürburgring GP | A compatible, licensed game installation and Windows Hypervisor Platform. The Windows release includes the reference cache. |

The Windows release contains compressed measurements for **Native Engine**. The source repository contains no private measurements or reference cache. [Build with your own measurements](BUILDING.md#build-and-test-the-full-launcher) or use **Local circuits** to load your files. The **Session** page uses the built-in layouts. Changes to local files do not replace them.

## Run a session

Use a server that you have permission to operate. Check that public lobby registration is off. Human drivers use their regular game clients.

1. Start practice or qualifying on the server. For **Native Engine**, use [short formation type 3](docs/circuit-sessions.md#prepare-the-server). Check the available pit boxes and grid slots.
2. On **Session**, select the engine. Select **Change circuit** and choose the circuit that runs on the server. This selection does not change the server.
3. Enter **Server IPv4**, **TCP port** and **UDP port**. The default ports are TCP 9232 and UDP 9231. Enter the **Driver password** only if the server requires it. Do not use the admin or spectator password.
4. Start with one bot. Select **Start bots** and check the pit exit in the game. You can select up to 24 bots if the server has enough slots.
5. Use the controls for the selected engine to change the driver list or disconnect the bots. The game server stays online.

| Engine | Add or remove a driver | Disconnect all bots |
| --- | --- | --- |
| **Native Engine** | **Add bot** or **Remove** while the pit lane is open in practice or qualifying | **Stop bots** |
| **Game Engine** | **Add driver** or **Remove driver**, then select the race number | **Stop session** |

Stop the bots before you change the engine or circuit. See [session settings, driver changes and disconnects](docs/circuit-sessions.md#start-and-stop-the-bots).

### Game setup

The v0.1.1 Windows ZIP includes a minimized reference cache in `Server Bots.exe` for Misano and experimental Nürburgring GP. You do not need a separate profile folder. Your game installation supplies the executable and racing line. Tests used game version 1.10.4.

1. On **Session**, select **Game Engine** and the circuit. The app looks for the local files.
2. If necessary, open **Game setup**. Use **Select game folder** to open the folder that contains `AC2`. Select **Go to session**.
3. Check the server settings and select **Start bots**. The app loads the circuit and prepares 24 simulation cars. It measures the physics rate before it connects the selected number of bots. **Drivers** shows the current step.

To test the installation without a server connection, select **Game setup** and **Run setup**. This optional test closes the simulation when it finishes. **Start bots** loads the simulation again. Skip the separate test if you want to connect now.

The v0.1.1 download also runs the offline test when you select the engine or circuit. The steps above apply to the current source.

If you build from source, supply your own records for [Misano](BUILDING.md#existing-misano-profiles) or [Nürburgring GP](docs/gp-profile.md). Under **Advanced**, use **Choose folder** to select the records for that circuit. You can also [include both sets in a private build](BUILDING.md#build-with-local-game-engine-data).

## Supported tracks

**Native Engine and Offline race · 25/25 layouts** in the Windows release, including additional content.

| A–I | K–P | R–Z |
| --- | --- | --- |
| Barcelona | Kyalami | Red Bull Ring |
| Brands Hatch | Laguna Seca | Silverstone |
| Circuit of the Americas | Misano | Snetterton |
| Donington | Monza | Spa-Francorchamps |
| Hungaroring | Mount Panorama | Suzuka |
| Imola | Nürburgring 24h | Valencia |
| Indianapolis | Nürburgring GP | Watkins Glen |
| | Oulton Park | Zandvoort |
| | Paul Ricard | Zolder |

**Game Engine** supports Misano. Nürburgring GP is experimental. The GP profile cannot run Nürburgring 24h.

The release tests started an offline grid with 24 cars on each built-in layout. Earlier [local practice tests](docs/circuit-sessions.md#check-all-25-local-circuits) used 24 cars per circuit. In [isolated server tests](docs/circuit-sessions.md#compare-the-times-with-the-server-results), three cars per circuit recorded matching lap and sector times. Those tests do not verify all pit boxes, track limits, collisions or car positions in a game client. Tests used ACCD. Compatibility with the official Assetto Corsa Competizione Dedicated Server remains unverified.

## Offline race

The independent simulator runs one formation lap and two timed laps. It does not connect to a server or report times to the lobby. Select **Circuits** to change the layout. A change starts a new race.

- Select a car on the map or in the standings to see speed, controls and road grade. A positive grade means uphill.
- Press **Space** to pause or continue. Select **1×**, **4×** or **16×** to change the speed.
- Select **Grid**, **Green** or **Finish** to pause at that point. Select **Replay** at the finish to watch again.
- Select **Stop** to clear the race. Select **Start race** to start again.

The viewer also has two test circuits, **Oval** and **Mixed**. **Pass** shows car 23 passing car 21 on the oval. Use **Track map** for a [JSON outline or a CSV racing line](docs/local-outlines.md). Use **Local CSV** for a [400 Hz position recording](simulator/README.md#run-a-race-on-a-closed-circuit).

### Local measurements and developer tools

Use **Local circuits** to [import a practice file](docs/circuit-sessions.md#import-a-practice-file), [record circuit measurements](docs/circuit-sessions.md#record-missing-files-on-windows), [check pit walls](docs/circuit-sessions.md#check-pit-walls-offline) or [load gearing](docs/circuit-sessions.md#use-local-gearing). Check estimated pit exits and sector positions before a server test.

The [standalone driver](docs/assigned-driver.md) accepts a grid, clock and traffic from another program. Use `driver --field` for offline tests. See [build instructions](BUILDING.md#build-the-standalone-driver), [measured pit lanes](docs/measured-pits.md) and [the Rust simulator](simulator/README.md).

## Files on your PC

The app writes its files to `data/` next to `Server Bots.exe`. Open **Game setup** and select **Open data folder**. The app does not save the driver password. It does not use a Windows user folder as a second storage location.

| Path in `data/` | Contents |
| --- | --- |
| `settings.json` | Server address, ports, bot count, circuit IDs, profile paths and preferences |
| `circuits/` | Optional local measurements for **Local circuits** |
| `profiles/misano/` and `profiles/nurburgring/` | Optional Game Engine profiles |
| `scene-cache/` | Alternative location for the Misano scene cache |
| `opponent-models/` | Optional vehicle references for Game Engine |
| `runs/` | Game Engine status, logs and diagnostics for each run or profile check |

To update, stop the bots and close the app. Extract the new ZIP to a new folder. Copy your own `data/` folder to the new location. If you used an older version with separate storage, transfer your files manually. Check saved paths after a move. Keep private files out of Git. Do not share your `data/` folder.

### Check a Game Engine lap

In **Drivers**, read **Reason and lap position**. The percentage gives the position around the circuit at the first sample that determined the result. The client checks the last measured lap. The server can still reject a time outside the session window.

| Reason | Observation |
| --- | --- |
| Outside the measured width | The centre of the car reached or crossed a measured track boundary. |
| Fewer than two loaded tyres on the road | At least two tyres carried load. Fewer than two of these tyres touched the road. |
| Track limits | The report does not identify which of the two checks failed. The published v0.1.1 Windows ZIP uses this general message. |
| Pit surface | The sample included a pit surface. |
| Fewer than two loaded tyres | The sample had too few loaded tyres to confirm track contact. |
| Missing evidence | The client could not verify the sample. Put the pointer on the message to see the tyre counts if surface data was missing. |
| Timing gap | More than 20 ms elapsed between samples in simulation time. |

In a build from this branch, move the pointer over a track limit message in the driver list. If the first failed check has complete tyre data, the box shows the number of loaded tyres and the number of these tyres on the road. It also shows the distance from the car centre to each measured limit. These values apply to one sample. They do not show the maximum distance during the incident.

A car can lose tyre load at a crest. The Game Engine checks the road before and after a short loss of load. These are the client limits. They do not specify the rules of the game server.

* At least two tyres must carry load at both ends. At least one tyre must carry load in one intermediate sample.
* All four tyres must report a road surface at each sample. The car centre must stay at least 2 m inside both track limits.
* The interval must be 60 ms or less and 4 m or less. These limits include both end samples.
* The car must move forward, up to 1 m per 10 ms sample. A missing sample, a sector line, the finish or a position reset stops this check.

The Game Engine uses a separate check for one missing tyre surface. It keeps the original observation for the driving controls. It waits for the next sample before it gives a lap result. All these conditions must apply.

* All four tyres carry load at all three samples. Only one tyre has no surface at the middle sample. The other three tyres stay on the same road materials.
* The samples 10 ms before and 10 ms after show the same road material for each tyre. A failed read or an unknown material cannot pass this check.
* The car centre stays at least 2 m inside both track limits. The car moves forward by a maximum of 1 m per sample. The interval does not cross a timing line or a position reset.

At Paul Ricard, a separate check applies from 70.0% of the lap to less than 70.2%. Both right tyres must have load on the road at all three samples. Both left tyres must be off the road at the first and last samples. At the middle sample, only one left tyre can have no surface data. The other left tyre must stay off the road. All four tyres must carry load. The car centre must stay at least 3 m inside both limits. The same time, distance and timing line checks apply. All known materials must stay the same. The missing tyre does not count as a tyre on the road.

The worker writes the reason, physics tick and track fraction to `lastMeasuredLap.issue` in the car's `status.json` entry. For a track limit, `reason` stays `Track limits`. The optional `limitCheck` field identifies the first failed check at that tick. A timing gap also has a duration in milliseconds. Check the entry during the session. A new completed lap replaces it. A new session clears it.

If a Game Engine session fails, select **Open session folder**. Check `worker.log`. To report a problem, give the app version, engine, circuit, session type and steps to reproduce it. Remove identifying information from log extracts.

## Project independence and game dependency

[mihiii1337](https://github.com/mihiii1337) develops Server Bots independently of ACCD and Assetto Corsa Competizione. The ACCD project and the game developer have no affiliation with Server Bots. Neither endorses it.

**Game Engine** uses Unicorn to run driving, physics and motion encoding routines from the game executable on your PC. **Native Engine** uses an independent Rust model. See the [runtime dependency map](docs/runtime-dependencies.md).

## License

The [MIT License](LICENSE) applies to original project code. It does not cover the game, measurements, user files or third-party components. See `THIRD-PARTY.txt` and `engine/UNICORN-COPYING.txt` in the ZIP for the component notices and the GPLv2 license for Unicorn Engine.
