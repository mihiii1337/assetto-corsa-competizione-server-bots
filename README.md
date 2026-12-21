# Assetto Corsa Competizione Server Bots

Add AI drivers to a server session or watch an offline race with 24 cars. Each bot connects as a separate driver. The server assigns the pit boxes and the starting grid.

**[Download v0.1.0 for Windows x64](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/releases/download/v0.1.0/Server-Bots-0.1.0-windows-x64.zip)** · [Release notes](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/releases/tag/v0.1.0) · [Build from source](BUILDING.md) · [Known issues](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues)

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
| **Game Engine** | Misano and experimental Nürburgring GP | A compatible, licensed local game installation, Windows Hypervisor Platform and compatible circuit data. A local build can include this data in the launcher. |

The Windows release contains compressed measurements for **Native Engine**. The source repository has no private measurements. [Build with your own measurements](BUILDING.md#build-and-test-the-full-launcher) or use **Local circuits** to load your files. The **Session** page uses the built-in layouts. Changes to local files do not replace them.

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

The Game Engine needs the initial vehicle states, pit positions, starting grid and scene for each circuit. Your game installation supplies the executable and racing line. The [local build option](BUILDING.md#build-with-local-game-engine-data) can include the other inputs in `Server Bots.exe`.

For a build with the data included, use these steps.

1. On **Session**, select **Game Engine** and the circuit. If the app finds your installation, it starts the check automatically.
2. If necessary, open **Game setup**. Select **Select game folder** and open the folder that contains `AC2`. Tests used game version 1.10.4.
3. Wait for the offline check. The app loads 24 cars and measures the physics rate. It reads the built-in data in memory. It does not create a profile folder or connect to a server. After the check, open **Session**.

The public v0.1.0 ZIP has no Game Engine reference data. For that version, select **Choose folder** and **Check profile**. For later builds without embedded data, select a prepared folder under **Advanced**. See [Misano](BUILDING.md#existing-misano-profiles) and [Nürburgring GP](docs/gp-profile.md). If you have no data, select **Native Engine**.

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
| Track limits | The car reached a track boundary, or fewer than two loaded tyres were on a legal surface while at least two carried load. |
| Pit surface | The sample included a pit surface. |
| Fewer than two loaded tyres | The sample had too few loaded tyres to confirm track contact. |
| Missing evidence | The client could not verify the sample. |
| Timing gap | More than 20 ms elapsed between samples in simulation time. |

The worker writes the reason, physics tick and track fraction to `lastMeasuredLap.issue` in the car's `status.json` entry. A timing gap also has a duration in milliseconds. Check the entry during the session. A new completed lap replaces it. A new session clears it.

If a Game Engine session fails, select **Open session folder**. Check `worker.log`. To report a problem, give the app version, engine, circuit, session type and steps to reproduce it. Remove identifying information from log extracts.

## Project independence and game dependency

[mihiii1337](https://github.com/mihiii1337) develops Server Bots independently of ACCD and Assetto Corsa Competizione. The ACCD project and the game developer have no affiliation with Server Bots. Neither endorses it.

**Game Engine** uses Unicorn to run driving, physics and motion encoding routines from the game executable on your PC. **Native Engine** uses an independent Rust model. See the [runtime dependency map](docs/runtime-dependencies.md).

## License

The [MIT License](LICENSE) applies to original project code. It does not cover the game, measurements, user files or third-party components. See `THIRD-PARTY.txt` and `engine/UNICORN-COPYING.txt` in the ZIP for the component notices and the GPLv2 license for Unicorn Engine.
