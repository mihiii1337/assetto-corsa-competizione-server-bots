# Circuit sessions on a private server

Use this experimental mode to test the independent Rust driver. The app uses local road measurements. It does not start the game. A human driver needs a separate game client to see the cars on the server.

## Prepare the server

1. Use a test server that you control. Set `registerToLobby` to `0` in the active ACCD configuration. Check this setting before you start the bots. The server can send valid lap times to the public lobby. A private IP address does not prevent this.
2. Select practice or qualifying before the race. Set `shortFormationLap` to `1` and `formationLapType` to `3` in the server settings. The tests used a 30-second countdown.
3. Reserve car numbers 101 to 124. Permit car model 35. Allow one connection and one free pit box for each bot. The grid can have a maximum of 24 slots. Include human drivers and empty slots in this count.

## Prepare the files

1. [Build the Windows app](../BUILDING.md) from source. To open the page directly, run this command from the project folder.

   ```powershell
   cargo run --locked --release --manifest-path rust-client/Cargo.toml --bin assetto-corsa-competizione-server-bots -- --circuits
   ```

2. Find the [file name for the circuit](assigned-driver.md#select-a-local-layout-by-server-id). Put the files in one local folder. The default folder is `%LOCALAPPDATA%\ACCD Bot Client\circuits`. If you have an earlier test folder under `offline-layouts\server-tracks-93`, the app can use it when the default folder is absent.
3. Supply the racing line, recorded heights, sector positions and one source for the pit lane. For example, use these files for the Red Bull Ring.

   | File | Function |
   | --- | --- |
   | `spielberg-raceline.csv` | Road path in game coordinates |
   | `spielberg-positions.csv` | [Recorded heights](local-outlines.md#add-height-from-a-recorded-drive) |
   | `spielberg-segments.json` | [End of sectors 1 and 2](local-outlines.md#measure-sector-positions-on-windows) |
   | `spielberg.private.lane.json` | [Pit lane and boxes](local-outlines.md#record-pit-boxes-and-height-on-windows) |

   You can replace the lane file with [a drive and its markers](measured-pits.md). Do not keep both sources in one folder. Keep these files outside Git.

## Start and stop the bots

1. Select **Circuit sessions**. Select **Folder** to change the folder. Use **Refresh** after you add a file.
2. Select the circuit on the server. The count shows how many sets of files the app found. The app checks the contents of the selected set at start.
3. Enter the private IPv4 address or loopback address. Enter the TCP and UDP ports. Select 1 to 24 bots. Enter the driver password only if the server requires it.
4. Select **Start bots**. The app saves the circuit ID, folder, address, ports and group size in `%LOCALAPPDATA%\ACCD Bot Client\settings.json`. Session garage uses the same address, ports and group size. The app does not save the password. A change to the address or a port clears both password fields.
5. Check the pit boxes and speeds. In the race, check the grid positions. The first crossing after green starts the clock for each car. A car that passed the line before green must cross it again to start its first timed lap. Allow time for two full laps. The table shows the times from the driver. Use the server results to confirm the times.
6. Select **Stop bots** before you change the circuit or group size. The app waits up to 12 seconds for the first UDP heartbeat from each connection. The group stops if a TCP connection closes or a car receives no heartbeat for 10 seconds. The app does not retry a rejected connection.

## Test limits

- Tests use isolated ACCD servers. They check the network messages and saved times. They do not verify each pit box, track limit, collision or car position in a game client.
- For the 24-hour Nürburgring layout, the app reads the sectors from `nordschleife-segments.json`. If the file or the `sectors` key is absent, the app shows a warning and uses 100, 8392 and 16784 metres. Correct invalid data before you start. The local Spa test uses a separate test line. Check the timing lines and pit order before you use a layout.
- The driver uses a short formation. Join before the race. Stop the group after the race if it is still connected. Start a new group for the next event.
- The source includes no private layouts. The simulator does not reproduce the original vehicle physics.
