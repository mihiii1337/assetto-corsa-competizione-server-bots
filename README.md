# Assetto Corsa Competizione Server Bots

A Windows desktop app by [mihiii1337](https://github.com/mihiii1337) for adding AI drivers to private Assetto Corsa Competizione sessions. Each bot joins as a separate participant. The server assigns its pit box and grid position. You can add and remove drivers while the session runs.

> [!WARNING]
> **Do not run bots on a server registered with the public lobby.** The server can report valid bot laps to the lobby even when the bots connect over LAN.
>
> As the operator, you are responsible for checking that registration is off before starting bots. The app does not check lobby registration or block connections based on it. On ACCD, verify that the active `cfg/configuration.json` has `"registerToLobby": 0`.

**[Download the Windows x64 preview](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/releases/tag/v0.1.0-preview.7)** · [Build from source](BUILDING.md) · [Known issues](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues)

Extract the complete ZIP into a new folder. Open **Server Bots.exe** and select **Offline race** to try the 24-car field. This mode needs only Windows x64 and DirectX 12.

> [!IMPORTANT]
> **Live sessions require an existing Misano profile and a matching local scene cache.** The preview cannot generate them on a fresh installation. Neither the ZIP nor the source includes game data. See [issue #5](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues/5) for first-run setup progress.

## Offline race

Use **Offline race** in the launcher or [build the separate viewer](BUILDING.md#build-the-offline-race). You need no game, profile, cache or server. The [Rust simulator](simulator/README.md#view-the-race) runs 24 cars. They complete one formation lap and two timed laps.

Preview 7 adds **Mixed** and **Local CSV**. A change of circuit clears the current race.

| Circuit | How to use it |
| --- | --- |
| **Oval** | The first race starts here. Watch car 23 pass car 21. |
| **Mixed** | Select this tab to start a race on a 2.03 km circuit with left and right turns. All cars have the same speed limits. |
| **Local CSV** | Select **Choose CSV**. Open a [400 Hz position file](simulator/README.md#run-a-race-on-a-closed-circuit). Enter the distance in metres to a point on a straight that the recording crosses twice. Select **Start race**. |

The local file supplies the road shape. The simulator sets its own green signal and timing lines. The cars use their own controls. The viewer accepts UTF-8 files of up to 24 MiB and 400,000 positions. It keeps the file selection in memory only.

- Select a car on the map or in the standings to see its speed and controls. **Grade** shows the slope in percent. A positive value means uphill. Height is relative to the green signal.
- Press **Space** to pause or resume. Select **1×**, **4×** or **16×** to change playback speed.
- Drag the time bar or select **Grid**, **Green** or **Finish** to pause at that point. **Pass** is available on the oval only.
- Select **Replay** at the finish to watch again. **Stop** clears the race from memory. Select **Start race** to run it again.

Offline races do not connect to a server or send lap times to the lobby. A local circuit uses a road 10 m wide and local test limits. The two built-in circuits are flat. **Local CSV** estimates the road slope from the vertical positions in the file. Use zero for all `y_m` values to test the same path on level ground.

### Control a race from another program

The [standalone driver](docs/assigned-driver.md) accepts grid positions and start times from a local program. It returns each car's position, controls and lap times. This mode works offline only. You can [build it from source](BUILDING.md#build-the-standalone-driver) without the game. Preview 7 does not include this command.

## Project independence and game dependency

Server Bots is developed independently of ACCD and Assetto Corsa Competizione. Neither the ACCD project nor Kunos Simulazioni is affiliated with or endorses Server Bots.

The Windows preview runs code from `AC2-Win64-Shipping.exe` in your separately installed, licensed copy of the game. The driver uses Unicorn to run the game's AI driving, vehicle physics and network motion encoding routines. This project distributes no game files.

The offline race uses a generic vehicle model. Live sessions still use the existing driver. See the [runtime dependency map](docs/runtime-dependencies.md) for the remaining work.

## Requirements for live sessions

- Windows x64 with DirectX 12 and Windows Hypervisor Platform enabled.
- A licensed copy of Assetto Corsa Competizione installed on the bot computer. The driver checks for the tested 1.10.4 executable.
- A server you manage, reachable through loopback or a private IPv4 address. Human drivers use their regular game clients.

The Windows package includes its native runtime. No Python installation or Rust toolchain is needed to run it.

## Supported tracks

**1/25 tracks supported** in the Windows preview. The total counts circuit layouts in the tested installation, including DLC.

| Track | Tested on |
| --- | --- |
| Misano World Circuit Marco Simoncelli | ACCD · qualifying, changes to the driver roster and short rolling starts |

Compatibility with the official Assetto Corsa Competizione Dedicated Server is a goal. Testing so far has used ACCD.

## Run a session

1. Extract the whole ZIP. Keep the `engine` folder next to `Server Bots.exe`.
2. Launch **Server Bots.exe** and open **Setup & files**. Select `AC2-Win64-Shipping.exe` and your prepared Misano profile folder.
3. Select **Check profile**. This checks the local files without joining the server.
4. In **Session garage**, enter the server IPv4 address and game ports. The defaults are TCP 9232 and UDP 9231. Enter the driver join password only if the server requires one.
5. Choose 1–24 bots within the available slots and press **Start bots**. Use **Add driver** or **Remove driver** to adjust the field. **Stop session** disconnects the bots and leaves the game server running.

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
