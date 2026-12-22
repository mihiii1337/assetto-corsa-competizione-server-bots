# Build Server Bots v0.1.1 for Windows

The [Windows release](README.md#first-start) contains 25 measured layouts for **Native Engine**. For **Game Engine**, `Server Bots.exe` includes a minimized reference cache for Misano and experimental Nürburgring GP. Select a compatible game installation (tested with 1.10.4). Only circuits with a built-in profile can run without a separate profile folder.

The source repository contains no private circuit files, game files, profiles or caches. Supply your own measurements and reference records for the circuits you use.

| Build | Data for server sessions |
| --- | --- |
| [Full launcher](#build-and-test-the-full-launcher) | The default script builds both engines without circuit measurements. Use **Local circuits** with your own files. Add `-CircuitFolder` at build time to include 25 layouts. **Game Engine** requires the installed game and compatible reference data. You can [include the data in a local build](#build-with-local-game-engine-data). |
| [Independent Windows app](#build-the-independent-windows-app) | Supply your own measurements. This package has no game worker. |
| [Offline viewer](#build-the-offline-race) or [standalone driver](#build-the-standalone-driver) | Use the test circuits or your own data. These builds do not require a game or a server for offline tests. |

You can run the standard unit tests without a game profile.

## Source layout

| Path | Purpose |
| --- | --- |
| `rust-client/` | Desktop UI, application icon, profile checks, session management and notice generator |
| `rust-bridge/` | Native driver, vehicle roster, timing, traffic, simulation interfaces and tests |
| `rust-guest/` | Field and race adapters compiled by `rust-bridge/build.rs` |
| `atomic_file.rs`, `checkpoint_json.rs` | Shared file replacement and save decoding |
| `Build-Portable.ps1` | Builds the selected Windows package, runs self-tests and creates the ZIP |
| [`simulator/`](simulator/README.md) | Rust model for the offline race in the launcher and the standalone viewer. The crate also provides command-line tests. |

## Toolchain and native library

Use Windows x64, PowerShell 7, the C++ build tools for MSVC with the Windows SDK, and stable Rust for `x86_64-pc-windows-msvc`. Run the commands below in the repository root.

### Build the independent Windows app

Use this command to build the circuit controller and the offline viewer in one executable. Give the ZIP a new file name. The script does not replace an existing ZIP.

```powershell
.\Build-Portable.ps1 -Independent -OutputPath .\dist\Circuit-Sessions.zip
```

The build uses the client manifest. It disables the game feature of the bridge. It does not build the game worker. The script tests the circuit page and the Rust driver with a limited search path. It then checks the four files in the package.

Extract the ZIP. Start `Circuit Sessions.exe`. Use **Offline race** to check **Oval** and **Mixed**. For a server session, follow the [circuit instructions](docs/circuit-sessions.md). You need no game installation for existing measurements. The recorder needs the game.

### Build the offline race

The viewer requires DirectX 12. It needs no game, profile, server, `engine` folder or Windows Hypervisor Platform. Cargo can download build dependencies on the first run.

```powershell
cargo build --release --locked --manifest-path .\rust-client\Cargo.toml --bin offline-race --target-dir .\target\offline
if ($LASTEXITCODE) { throw "Build failed" }
$exe = (Resolve-Path .\target\offline\release\offline-race.exe).Path
$test = Start-Process -FilePath $exe -ArgumentList '--self-test' -WindowStyle Hidden -Wait -PassThru
if ($test.ExitCode) { throw "Offline race test failed" }
& $exe
```

The self-test checks **Oval** and **Mixed** without opening a window. It checks the grid, the speed of all 24 cars at green and both timed laps for each car. The last command starts the [viewer](README.md#offline-race).

The launcher built from this source also includes **Offline race**. Stop any live session on **Session** before you select **Offline race**. You can also start `Server Bots.exe` with `--offline`.

Run the viewer tests from the repository root. The tests use temporary CSV and JSON files and simulated clicks. They also run both Windows entry points with empty profiles. To test one local circuit, use [the map check](docs/local-outlines.md#command-line).

```powershell
cargo test --release --locked --manifest-path .\rust-client\Cargo.toml --lib --test offline_startup
```

For an optional test with three local position recordings, set `ACC_BOT_LONG_TRACE`, `ACC_BOT_TRACE_26` and `ACC_BOT_TRACE_93` to their file paths. Each file must have two crossings of the test line at 640 m. This test expects a race longer than 240 simulated seconds. It checks **Green**, **Finish**, **Replay** and **Stop** on each route. Keep recordings outside the repository.

```powershell
cargo test --release --locked --manifest-path .\rust-client\Cargo.toml --lib recorded_races_reach -- --ignored --nocapture
```

### Build the standalone driver

Run these commands from the repository root. Keep the output in a separate folder. The standalone driver uses the Rust simulator. It needs no installed game, private profile, Unicorn or Windows Hypervisor Platform.

```powershell
cargo build --manifest-path .\rust-bridge\Cargo.toml --no-default-features --locked --release --bin driver --target-dir .\target\field
& .\target\field\release\driver.exe --self-test
cargo test --manifest-path .\rust-bridge\Cargo.toml --no-default-features --locked --profile release-test --all-targets --target-dir .\target\field
```

The self-test returns exit code 0 on success. Use the [two-car example](docs/assigned-driver.md#drive-two-cars) to check the output. The `release-test` profile uses the same panic behavior for the test program and the driver.

To link the C runtime into the standalone driver, open a new PowerShell session. Then set `$env:RUSTFLAGS = '-C target-feature=+crt-static'` and add `--target x86_64-pc-windows-msvc` to the build command. The executable is then in `target/field/x86_64-pc-windows-msvc/release/`. See the [Linux build steps](docs/assigned-driver.md#run-on-linux) for the Linux version.

Keep the default features and compiler flags for the full launcher. Its Game Engine worker needs the native library. The desktop driver also accepts `--field`. Keep it in the `engine` folder.

### Native library for Game Engine

Only the full launcher package needs the Windows x64 `unicorn.dll` from Unicorn Engine 2.1.4. You can use the copy in the extracted release under `engine`. To obtain it independently, extract `unicorn/lib/unicorn.dll` from the [Windows x64 wheel on PyPI](https://pypi.org/project/unicorn/2.1.4/#files) with a ZIP reader. The wheel is a download container. The app loads the DLL directly.

| File | SHA-256 |
| --- | --- |
| `unicorn-2.1.4-cp37-abi3-win_amd64.whl` | `d7107500c64ce5c168fbff6bef9485b5db1350050036f4cea568650cf8bdbdf5` |
| `unicorn.dll` | `010d85dce84b8f6ffaec3d5420f1b5f7768f859eb831be574c7da23e656ee8f1` |

The [upstream source distribution](https://pypi.org/project/unicorn/2.1.4/#files) is available separately. See `rust-bridge/UNICORN-COPYING.txt` for the library's license. The Windows ZIP also includes `THIRD-PARTY.txt` with Rust dependency notices.

## Build and test the full launcher

Put the [verified DLL](#native-library-for-game-engine) in `dist/engine/`. The script refuses to overwrite an existing ZIP. Use a new output path for a subsequent build.

```powershell
$dll = (Resolve-Path .\dist\engine\unicorn.dll).Path
$env:Path = (Split-Path $dll) + ';' + $env:Path
cargo test --release --locked --manifest-path .\rust-bridge\Cargo.toml --lib
cargo test --release --locked --manifest-path .\rust-client\Cargo.toml
.\Build-Portable.ps1 -UnicornDll $dll -OutputPath "$PWD\dist\Server-Bots-windows-x64.zip" -BuildCache "$PWD\target\portable"
```

This command builds the full launcher without the optional circuit data. The **Session** page shows **Use local files** for **Native Engine**. Supply your own [circuit files](docs/circuit-sessions.md#prepare-the-files). **Oval**, **Mixed**, **Track map** and **Local CSV** work without the circuit package.

### Compile all 25 circuits into the launcher

1. Prepare [a complete set of measurements](docs/circuit-sessions.md#prepare-the-files) for each of the [25 circuit IDs](docs/assigned-driver.md#select-a-local-layout-by-server-id). Put all sets in one folder outside the checkout. Use only measurements you have permission to distribute.
2. Use the same DLL as above. Replace the example path with the folder that contains your measurements. Choose a new ZIP name.

```powershell
$layouts = (Resolve-Path -LiteralPath 'D:\Measurements\circuits').Path
.\Build-Portable.ps1 -UnicornDll $dll -CircuitFolder $layouts -OutputPath "$PWD\dist\Server-Bots-local-layouts-windows-x64.zip" -BuildCache "$PWD\target\portable"
```

The [compiler](rust-client/examples/pack_layouts.rs) validates each set, then compresses the numeric layouts. The build includes this binary data in `Server Bots.exe`. It does not copy the input files to the ZIP. Compression does not make the measurements confidential. The script stops if a required layout is missing or invalid. It runs the executable with `--check-circuits` before it creates the ZIP. The `-Independent` build does not accept `-CircuitFolder`.

Extract the ZIP to a separate writable directory. Keep the `engine` folder next to `Server Bots.exe`. Open the launcher, select **Native Engine**, select a circuit and open **Offline race**. The app saves settings and run files in `data/` next to the executable. Keep the build cache, ZIP, measurements and `data/` folder out of Git.

## Build with local Game Engine data

Use `-LocalReferenceFolder` only for a private copy. Supply one or more complete reference sets and the matching game installation on the build computer. The packer checks the file list and package metadata. It records SHA-256 values for the installed packages. It does not copy the game executable or game packages.

```powershell
.\Build-Portable.ps1 -OutputPath .\dist\local.zip -UnicornDll 'D:\Tools\unicorn.dll' -LocalReferenceFolder 'D:\Local\profiles' -GameFolder 'D:\Games\Assetto Corsa Competizione' -CircuitFolder 'D:\Local\circuits'
```

Use one folder per [circuit ID](docs/assigned-driver.md#select-a-local-layout-by-server-id). Use the exact server ID as the folder name. Include only complete folders. Each folder must contain its own scene. Use the [Misano file list](#existing-misano-profiles) for Misano. All other circuits require the [additional records](docs/gp-profile.md#required-local-data) and a scene named `<id>.private.json.gz`. The [compiler](rust-client/examples/pack_references.rs) rejects an incorrect scene ID or extra files. The Native Engine layouts do not supply Game Engine profiles.

The source supports the 25 circuit IDs. Only Misano and Nürburgring GP have completed the offline test with 24 cars. The circuit menu shows the data source for each layout. For a circuit without a built-in profile, add your own complete folder under `data/profiles/<id>/`. The launcher checks each circuit separately.

Keep the local ZIP, EXE and build cache private. Compression does not prevent extraction. Do not commit the inputs, the binary pack or build products. Omit `-LocalReferenceFolder` and `-GameFolder` for a build without private game data. The script checks the output mode before it creates the ZIP.

The launcher reads the index in memory. It sends only the selected profile to the driver through a local pipe. Both check the game version and circuit data. If the package timestamps change, the app can verify the package contents. This can take longer.

### Prepare a local profile

Use the [measurement checklist](docs/game-measurements.md). Keep all inputs outside Git. The following tools check existing data. They do not create the road surface or record a session.

For a circuit other than Misano, put the qualifying saves, driver records and garage measurements in the profile folder. Use the same field in each save. Set the test process search path as described below. Then create the pit index. Use a new file for the output.

```powershell
$env:ACC_BOT_PIT_PROFILE = 'D:\Local\profiles\spa'
$env:ACC_BOT_PIT_OUTPUT = Join-Path $env:ACC_BOT_PIT_PROFILE 'pit-starts.private.json'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib build_measured_pit_index -- --ignored
$env:ACC_BOT_TEST_QUALIFYING = $env:ACC_BOT_PIT_PROFILE
$env:ACC_BOT_TEST_CIRCUIT = 'spa'
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib measured_sector_gates -- --ignored --nocapture
```

You can add an optional `timingSamples` field next to `identity` and `scene` in the private scene file. Supply three arrays in sector order. For each line, use the track position at the recorded split time on one valid practice lap per driver. Use 5 to 24 drivers. Use a fraction of a lap from 0 to 1. If the finish line is at the position wrap, use an empty third array.

The simulator uses the median position for each line. The range of each set must not exceed 0.0005 laps. Each median must agree with the lower hundredth in the flying checkpoint. Check the results against separate qualifying and race laps. Without this field, the simulator uses the checkpoint positions.

After you add the scene and race records, create the file list. This command checks the circuit and the checkpoint hashes. It does not replace an existing manifest.

```powershell
cargo run --locked --release --manifest-path .\rust-client\Cargo.toml --example build_manifest -- $env:ACC_BOT_PIT_PROFILE
```

### Check the installed circuits

Set `ACC_BOT_TEST_GAME` to the full path of the supported game executable. Add the folder with `unicorn.dll` to the test process search path. Run this test to load all 25 racing lines with the installed game reader.

```powershell
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib installed_lines_on_all_circuits -- --ignored --nocapture
```

A racing line does not supply the pit lane, the surface, the cars or the grid.

To check one complete profile, set `ACC_BOT_TEST_PROFILE` to the circuit folder. Use the circuit ID as the folder name. Put the scene file in that folder. The test checks 600 pit assignments and 600 grid assignments. It does not start the game or connect to a server.

```powershell
$env:ACC_BOT_TEST_PROFILE = $env:ACC_BOT_PIT_PROFILE
cargo test --locked --manifest-path .\rust-bridge\Cargo.toml --lib selected_circuit_supports_all_pit_and_race_placements -- --ignored --nocapture
```

To check all assignments, set `ACC_BOT_TEST_PROFILES` to a folder with all 25 full profiles. Run `all_circuits_support_all_pit_and_race_placements` with the same test command. For each available profile, run the launcher with `--setup-game "<game folder>" <id>`. Wait for exit code 0 and check the `profile-ready` result before a private driving test.

## Existing Misano profiles

For a source build without a reference cache, select **Game Engine** and **Misano** on **Session**. If necessary, open **Game setup** and select the game installation. To select a reference folder manually, open **Advanced** and select **Choose folder**. The following layout describes an existing Misano reference set. See [Nürburgring GP](docs/gp-profile.md) for the extra inputs and checks for that layout. Profile generation is tracked in [issue #5](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues/5).

```text
misano/
  drivers.private.json
  driver-checkpoint-hashes.private.json
  checkpoint/                   qualifying save, cars in their boxes
  flying/
    drivers.private.json
    driver-checkpoint-hashes.private.json
    checkpoint/                 matching qualifying save on track
  race-start/
    grid-reference/             race save
    original-grid-physics.private.jsonl.gz
    original-formation-slot-rules.private.jsonl.gz
  misano.private.json.gz        or in data/scene-cache/ next to the app
```

Use the same number for the header (H), physics (P) and race (R) files in each save. Include the matching U file for the baseline and flying checkpoints and for the GP session start. The grid needs H, P and R only. The launcher checks the profile against the executable, the racing line, package metadata and checkpoint hashes. Select **Run setup** after you change your installation.

To test automatic setup from PowerShell, use the extracted launcher. Replace the sample game path with your local folder. Use `nurburgring` for the GP circuit.

```powershell
$game = 'D:\Games\Assetto Corsa Competizione'
$process = Start-Process -FilePath '.\Server Bots.exe' -ArgumentList "--setup-game `"$game`" misano" -Wait -PassThru
$process.ExitCode
```

The command uses the built-in data if available. Otherwise it uses the portable data folder. It ignores manual profile overrides. It does not start a server session. Exit code 0 indicates that the offline check passed. See `data/runs/` for the status and log files.

## Optional integration tests

The tests marked `#[ignore]` need additional local inputs. The simulator tests use `ACC_BOT_TEST_GAME`, `ACC_BOT_TEST_SCENE`, `ACC_BOT_TEST_GARAGE` and `ACC_BOT_TEST_CHECKPOINT`. Set these to the game executable, scene cache, stationary physics save and flying physics save respectively. Some cases also use local opponent models.

With those four inputs set, run the two offline Misano checks in sequence. One follows five cars as they leave boxes 2–6 and drive for 175 seconds. The other suppresses the first start for two cars and checks that each uses its starter once and moves away. Both tests use the local simulator without opening a game connection.

```powershell
cargo test --release --locked --manifest-path .\rust-bridge\Cargo.toml --lib worker::offline -- --ignored --skip local_pit_trajectory --skip worker::offline::gp:: --skip installed_lines_on_all_circuits --test-threads 1 --nocapture
```

### Optional private reference recording

The separate `local_pit_trajectory` test uses those same four inputs and the licensed Windows installation. It never joins a server. It records positions only. Keep this output outside the checkout. Choose a new output path for each run. The filename selects the fixture.

| Filename | Car | Box | Simulated duration |
| --- | ---: | ---: | ---: |
| `misano-6.private.csv` | 6 | 2 | 32 s |
| `misano-76.private.csv` | 76 | 6 | 150 s |
| `misano-26.private.csv` | 26 | 4 | 150 s |
| `misano-93.private.csv` | 93 | 3 | 150 s |

```powershell
$private = Join-Path ([IO.Path]::GetTempPath()) ([guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $private | Out-Null
$env:ACC_BOT_REFERENCE_OUT = Join-Path $private 'misano-6.private.csv'
cargo test --release --locked --manifest-path .\rust-bridge\Cargo.toml --lib local_pit_trajectory -- --ignored --test-threads 1 --nocapture
if ($LASTEXITCODE) { throw "Reference run failed" }
cargo test --release --locked --offline --manifest-path .\simulator\Cargo.toml --test private_trace misano_pit_exit -- --ignored --nocapture
```

Only the first test runs the Game Engine worker. The second reads the positions with the [independent simulator](simulator/README.md). Keep the results outside the source tree and release archive.

For a longer run, set `ACC_BOT_REFERENCE_OUT` to a new path ending in one of the 150 s filenames above. Repeat the `local_pit_trajectory` command, then run the longer regression on that recording.

```powershell
$env:ACC_BOT_LONG_TRACE = $env:ACC_BOT_REFERENCE_OUT
cargo test --release --locked --offline --manifest-path .\simulator\Cargo.toml --test private_trace misano_long_trace -- --ignored --nocapture
```

### Disposable server tests

The packaged tests in `rust-bridge/tests/portable_session.rs` use `MISANO_TEST_LAUNCHER` and `MISANO_TEST_DATA` for the extracted launcher and a data-only Misano profile. The password rejection test starts its own loopback listener. The driving tests require a disposable Misano server with ports in the 36000–65535 range. A local harness supplies `MISANO_DISPOSABLE_FIXTURE` as a JSON array containing the test server IPv4 address, TCP port, UDP port and temporary join password. For non-loopback fixtures also set `MISANO_TEST_SERVER_IP` to that same address. Never point these tests at a production session.
