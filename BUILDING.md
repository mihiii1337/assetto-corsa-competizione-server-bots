# Building the Windows preview

You can build the desktop application, run the offline race and run the ordinary unit tests without a game profile. Session garage requires the game and private reference files. The independent app can use existing circuit measurements on a computer without the game.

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

Use Windows x64, PowerShell 7, the Microsoft C++ build tools with the Windows SDK, and stable Rust for `x86_64-pc-windows-msvc`. The preview was built with Rust 1.99.1. Run the commands below in the repository root.

### Build the independent Windows app

Use this command to build the circuit controller and the offline viewer in one executable. Give the ZIP a new file name. The script does not replace an existing ZIP.

```powershell
.\Build-Portable.ps1 -Independent -OutputPath .\dist\Circuit-Sessions.zip
```

The build uses the client manifest. It disables the game feature of the bridge. It does not build the game worker. The script tests the circuit page and the Rust driver with a limited search path. It then checks the four files in the package.

Extract the ZIP. Start `Circuit Sessions.exe`. Use **Offline race** to check the built-in circuits. For a private server, follow the [circuit instructions](docs/circuit-sessions.md). You need no game installation for existing measurements. The recorder needs the game.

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

The self-test checks both built-in circuits without opening a window. It checks the grid, the speed of all 24 cars at green and both timed laps for each car. The last command starts the [viewer](README.md#offline-race).

The launcher built from this source also includes **Offline race**. Stop any live session in **Session garage** before you select **Offline race**. You can also start `Server Bots.exe` with `--offline`.

The portable ZIP includes the **Offline race** page in `Server Bots.exe` from `v0.1.0-preview.6` onwards. Version `v0.1.0-preview.7` adds the mixed circuit and local CSV files with road grades. Use the steps above to build `offline-race.exe` separately.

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

Preview 9 includes separate offline drivers for Windows and Linux x64. The Windows standalone release links the C runtime into the executable. To build that version in a new PowerShell session, set `$env:RUSTFLAGS = '-C target-feature=+crt-static'` and add `--target x86_64-pc-windows-msvc` to the build command. The executable is then in `target/field/x86_64-pc-windows-msvc/release/`. See the [Linux build steps](docs/assigned-driver.md#run-on-linux) for the Linux version.

Keep the default features and compiler flags for the full launcher. Its Session garage driver needs the native library. The desktop driver also accepts `--field`. Keep it in the `engine` folder.

### Native library for Session garage

Only the full launcher package needs the Windows x64 `unicorn.dll` from Unicorn Engine 2.1.4. You can use the copy in the extracted release under `engine`. To obtain it independently, extract `unicorn/lib/unicorn.dll` from the [Windows x64 wheel on PyPI](https://pypi.org/project/unicorn/2.1.4/#files) with a ZIP reader. The wheel is a download container. The app loads the DLL directly.

| File | SHA-256 |
| --- | --- |
| `unicorn-2.1.4-cp37-abi3-win_amd64.whl` | `d7107500c64ce5c168fbff6bef9485b5db1350050036f4cea568650cf8bdbdf5` |
| `unicorn.dll` | `010d85dce84b8f6ffaec3d5420f1b5f7768f859eb831be574c7da23e656ee8f1` |

The release includes the [upstream source distribution](https://pypi.org/project/unicorn/2.1.4/#files) as a separate download. See `rust-bridge/UNICORN-COPYING.txt` for the library's license. The Windows ZIP also includes `THIRD-PARTY.txt` with Rust dependency notices.

## Build and test the full launcher

Put the verified DLL in `dist/engine/`. The script refuses to overwrite an existing ZIP. Use a new output path for a subsequent build.

```powershell
$dll = (Resolve-Path .\dist\engine\unicorn.dll).Path
$env:Path = (Split-Path $dll) + ';' + $env:Path
cargo test --release --locked --manifest-path .\rust-bridge\Cargo.toml --lib
cargo test --release --locked --manifest-path .\rust-client\Cargo.toml
.\Build-Portable.ps1 -UnicornDll $dll -OutputPath "$PWD\dist\Server-Bots-windows-x64.zip" -BuildCache "$PWD\target\portable"
```

Extract the ZIP into a separate directory and start `Server Bots.exe`. The launcher starts `engine/driver.exe` as a child process. Keep the whole directory together.

## Existing Misano profiles

Select the circuit and the profile root in **Setup & files**. The following layout describes an existing Misano reference set. See [Nürburgring GP](docs/gp-profile.md) for the extra inputs and checks for that layout. Profile generation is tracked in [issue #5](https://github.com/mihiii1337/assetto-corsa-competizione-server-bots/issues/5).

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
  misano.private.json.gz        or in the local scene-cache folder
```

Each save uses a matching set of header, physics and race JSON files. The launcher checks the profile against the executable, the racing line, package metadata and checkpoint hashes. Run **Check profile** after changing your installation.

## Optional integration tests

The tests marked `#[ignore]` need additional local inputs. The simulator tests use `ACC_BOT_TEST_GAME`, `ACC_BOT_TEST_SCENE`, `ACC_BOT_TEST_GARAGE` and `ACC_BOT_TEST_CHECKPOINT`. Set these to the game executable, scene cache, stationary physics save and flying physics save respectively. Some cases also use local opponent models.

With those four inputs set, run the two offline Misano checks in sequence. One follows five cars as they leave boxes 2–6 and drive for 175 seconds. The other suppresses the first start for two cars and checks that each uses its starter once and moves away. Both tests use the local simulator without opening a game connection.

```powershell
cargo test --release --locked --manifest-path .\rust-bridge\Cargo.toml --lib worker::offline -- --ignored --skip local_pit_trajectory --skip worker::offline::gp:: --test-threads 1 --nocapture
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
$private = Join-Path $env:LOCALAPPDATA ("ACCD Bot Client/runs/" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $private | Out-Null
$env:ACC_BOT_REFERENCE_OUT = Join-Path $private 'misano-6.private.csv'
cargo test --release --locked --manifest-path .\rust-bridge\Cargo.toml --lib local_pit_trajectory -- --ignored --test-threads 1 --nocapture
if ($LASTEXITCODE) { throw "Reference run failed" }
cargo test --release --locked --offline --manifest-path .\simulator\Cargo.toml --test private_trace misano_pit_exit -- --ignored --nocapture
```

Only the first test runs the preview driver. The second reads the positions with the [independent simulator](simulator/README.md). No reference data is included in the source tree or the release archive.

For a longer run, set `ACC_BOT_REFERENCE_OUT` to a new path ending in one of the 150 s filenames above. Repeat the `local_pit_trajectory` command, then run the longer regression on that recording.

```powershell
$env:ACC_BOT_LONG_TRACE = $env:ACC_BOT_REFERENCE_OUT
cargo test --release --locked --offline --manifest-path .\simulator\Cargo.toml --test private_trace misano_long_trace -- --ignored --nocapture
```

### Disposable server tests

The packaged tests in `rust-bridge/tests/portable_session.rs` use `MISANO_TEST_LAUNCHER` and `MISANO_TEST_DATA` for the extracted launcher and a data-only Misano profile. The password rejection test starts its own loopback listener. The driving tests require a disposable Misano server with ports in the 36000–65535 range. A local harness supplies `MISANO_DISPOSABLE_FIXTURE` as a JSON array containing the private IPv4 address, TCP port, UDP port and temporary join password. For non-loopback fixtures also set `MISANO_TEST_SERVER_IP` to that same address. Never point these tests at a production session.
