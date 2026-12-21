# Check a Nürburgring GP profile

This experimental **Game Engine** profile requires a prepared scene cache. The built-in **Native Engine** layout and an offline track map cannot replace the profile.

## Select the profile

1. Stop the bot session. On **Session**, select **Game Engine**.
2. Select **Change circuit** and **Nürburgring GP**. Open **Game setup**. Select your game installation. Use **Choose folder** to open the folder that contains `drivers.private.json` for that circuit. Keep the two circuit profiles in separate folders.
3. Select **Check profile**. This operation reads files on this computer. It does not connect to a server.
4. Before a private test, check that the server uses `nurburgring`. The `nurburgring_24h` layout needs different data. Check that public lobby registration is off.

The app stores the last selection and the two folder paths separately. The circuit selector is locked while the session runs. Changing the circuit in the app does not change the track on the server.

If you have no saved GP folder, the app looks for the manifest and scene cache in `data/profiles/nurburgring/` next to `Server Bots.exe`. You must still check the profile before a test.

## Required local data

Use an existing set of measurements from the same installation. The source and packages contain no profiles. The launcher does not record these measurements or build the scene cache.

| Input | Purpose |
| --- | --- |
| `checkpoint/` and `flying/checkpoint/` | Qualifying positions and a moving field |
| `drivers.private.json`, `driver-checkpoint-hashes.private.json` and the copies under `flying/` | Match each driver to the correct car and checkpoint |
| `session-start/checkpoint/` | Stationary cars for drivers who already moved in the qualifying checkpoint |
| `garage.private.json` and `pit-starts.private.json` | Match the measured positions with the corresponding boxes and driver states |
| `race-start/grid-reference/` and the two compressed race references | Grid positions, starting states and formation rules |
| `nurburgring.private.json.gz` | Local scene, road and vehicle data for this installation |
| `provenance.private.json` | File names and SHA-256 values for the prepared profile |

Keep the GP cache in the selected folder. A cache from another layout will fail the check. If a check fails, select the matching folder or restore the original measurement set. Do not rename the Misano profile.

## Test coverage

Local tests checked 24 drivers against 25 pit boxes and 25 grid positions. A separate test loaded the field from a cold start. It checked practice, qualifying, a simulated start signal and a return to the pits. Five drivers also ran for 175 simulated seconds. These tests used no network connection.

The private tests require the original local measurements. For the two-profile data test, set `ACC_BOT_TEST_GP_PROFILE`, `ACC_BOT_TEST_MISANO_PROFILE` and `ACC_BOT_TEST_MISANO_SCENE`. Use the Windows build environment described in [BUILDING.md](../BUILDING.md).

```powershell
cargo test --manifest-path rust-bridge/Cargo.toml --locked --lib both_profiles_support_all_pit_and_race_placements -- --ignored
```

For the GP cold start test, also set `ACC_BOT_TEST_GAME` to the installed game executable. Add the folder of the matching Windows runtime library to the process path. Use Windows Hypervisor Platform. Run this test separately from the Misano driving tests.

```powershell
cargo test --manifest-path rust-bridge/Cargo.toml --locked --profile release-test --lib -- installation::simulator::worker::offline::gp::cold_start_practice_qualifying_and_grid --exact --ignored --test-threads 1 --nocapture
```

In a separate test, five bots connected to a private ACCD server on the same PC. Public lobby registration and LAN discovery were off. The server assigned five different pit boxes. It saved a valid qualifying lap for each car. The three sector times for each car added up to its lap time. The five grid positions matched the qualifying order.

All five cars completed a short rolling start. The highest speed the bot client recorded during the final approach was 69.28 km/h. The test did not verify a full race lap, a full formation lap or the view from a human driver’s car.

The older single-track C entry points still use Misano.
