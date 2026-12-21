# Windows dependency inventory

Scope is `0.1.1` on `x86_64-pc-windows-msvc`, using Cargo and Rust 1.99.1. These are third-party declarations. This inventory assigns no license to Server Bots.

## What the package uses

The two shipping lockfiles are [rust-client/Cargo.lock](../rust-client/Cargo.lock) and [rust-bridge/Cargo.lock](../rust-bridge/Cargo.lock). The [bridge build script](../rust-bridge/build.rs) compiles the two `no_std` guest adapters directly with `rustc`.

| Consumer | Direct package versions | Cargo license |
| --- | --- | --- |
| Both programs | flate2 1.1.11, serde 1.0.230, serde_json 1.0.157, sha2 0.10.9 | `MIT OR Apache-2.0` |
| Server Bots.exe | eframe 0.31.1, wgpu 24.0.5 | `MIT OR Apache-2.0` |
| Server Bots.exe | rfd 0.15.4 | `MIT` |
| Launcher build only | winresource 0.1.34 | `MIT` |
| engine/driver.exe | goblin 0.10.7 | `MIT` |
| engine/driver.exe | windows-sys 0.59.0 | `MIT OR Apache-2.0` |

The separate [simulator/Cargo.lock](../simulator/Cargo.lock) contains only `server-bots-sim 0.1.1`. The simulator uses only the Rust standard library. The installed toolchain's `share/doc/rust/COPYRIGHT-library.html` records `Apache-2.0 OR MIT` for the standard library, with file-specific exceptions and dependency notices. Find that file under the directory printed by `rustc --print sysroot`.

## Game Engine library and embedded fonts

- **Unicorn Engine 2.1.4** ships as `engine/unicorn.dll`. The [packager](../Build-Portable.ps1) checks its [SHA-256](../BUILDING.md#toolchain-and-native-library) and includes [engine/UNICORN-COPYING.txt](../rust-bridge/UNICORN-COPYING.txt), the GPL version 2 text. The companion `unicorn-2.1.4.tar.gz` identifies the engine as GPLv2 in `src/README.md`. Its Python package metadata separately says “BSD License”. The archive has additional notices in `src/include/unicorn/unicorn.h` (LGPL2) and `src/qemu/{LICENSE,COPYING,COPYING.LIB}`. The ZIP contains the native DLL without the Python package.
- **epaint_default_fonts 0.31.1** embeds four fonts. Its manifest declares `(MIT OR Apache-2.0) AND OFL-1.1 AND Ubuntu-font-1.0`. The ZIP's `THIRD-PARTY.txt` includes the following four source notices.

| Font | Vendor declaration | File under `fonts/` |
| --- | --- | --- |
| Hack Regular | MIT, DejaVu public-domain contributions and Bitstream Vera License with reserved names | `Hack-Regular.txt` |
| Noto Emoji Regular | OFL-1.1 | `OFL.txt` |
| Ubuntu Light | Ubuntu-font-1.0 | `UFL.txt` |
| Emoji Icon Font | MIT | `emoji-icon-font-mit-license.txt` |

The game executable and racing line come from the user's separate installation. In the Windows ZIP, `Server Bots.exe` includes 25 numeric layouts for Native Engine and a minimized Game Engine reference cache for Misano and experimental Nürburgring GP. The source repository contains no private measurements or reference cache.

## Cargo declarations and notice coverage

The two Windows dependency trees have **181 distinct external package versions** across normal and build edges, including procedural macros. The [notice generator](../rust-client/examples/release_notices.rs) uses the broader target-filtered metadata set. That set contains **192** external package versions. Compare the index in `THIRD-PARTY.txt` with the output of the commands below. These counts include build tools as well as application dependencies.

| Manifest expression (verbatim) | Tree | Notice index |
| --- | ---: | ---: |
| `MIT OR Apache-2.0` | 96 | 100 |
| `MIT` | 17 | 19 |
| `Unicode-3.0` | 18 | 18 |
| `Apache-2.0 OR MIT` | 11 | 11 |
| `Apache-2.0` | 9 | 9 |
| `MIT/Apache-2.0` | 5 | 6 |
| `MIT OR Apache-2.0 OR Zlib` | 3 | 5 |
| `Unlicense OR MIT` | 4 | 4 |
| `Apache-2.0/MIT` | 2 | 2 |
| `BSD-2-Clause OR Apache-2.0 OR MIT` | 1 | 2 |
| `BSD-3-Clause OR Apache-2.0` | 2 | 2 |
| `BSL-1.0` | 2 | 2 |
| `MIT OR Zlib OR Apache-2.0` | 2 | 2 |
| `Zlib` | 1 | 2 |
| `Zlib OR Apache-2.0 OR MIT` | 2 | 2 |
| `(MIT OR Apache-2.0) AND OFL-1.1 AND Ubuntu-font-1.0` | 1 | 1 |
| `(MIT OR Apache-2.0) AND Unicode-3.0` | 1 | 1 |
| `0BSD OR MIT OR Apache-2.0` | 1 | 1 |
| `Apache-2.0 AND MIT` | 1 | 1 |
| `CC0-1.0` | 1 | 1 |
| `ISC` | 1 | 1 |

**Notice coverage to review.** The generator indexes every package but appends notice text only for matching files in each crate root and the font directory. The cached archives for 19 packages have no matching file. Their license expressions appear in the index without a package-specific text entry. These are clipboard-win, codespan-reporting, ecolor, eframe, egui, egui-wgpu, egui-winit, emath, epaint, gl_generator, gpu-alloc, gpu-alloc-types, gpu-descriptor, gpu-descriptor-types, hexf-parse, khronos_api, naga, profiling and spirv.

## Reproduce offline

Run in PowerShell 7 from the checkout root with the locked dependencies cached. Each row includes the exact package version and license. Compare `$index` with the package lines at the top of the extracted `THIRD-PARTY.txt`.

```powershell
$target = 'x86_64-pc-windows-msvc'
$index = foreach ($dir in 'rust-client','rust-bridge') {
    $argsForCargo = @('--locked','--offline','--manifest-path',"$dir/Cargo.toml")
    $metadata = cargo metadata @argsForCargo --format-version 1 --filter-platform $target | ConvertFrom-Json
    if ($LASTEXITCODE) { throw "Metadata failed for $dir" }
    $metadata.packages | Where-Object source | ForEach-Object { "$($_.name) $($_.version) | $($_.license)" }
}
$index = $index | Sort-Object -Unique
$tree = foreach ($dir in 'rust-client','rust-bridge') {
    cargo tree --locked --offline --manifest-path "$dir/Cargo.toml" --target $target --edges normal,build --prefix none --format '{p} | {l}'
    if ($LASTEXITCODE) { throw "Tree failed for $dir" }
}
$tree = $tree | ForEach-Object {
    $_ -replace ' \(proc-macro\)', '' -replace ' \(\*\)$', '' -replace ' v(\d)', ' $1'
} | Where-Object { $_ -in $index } | Sort-Object -Unique
$tree
Compare-Object $tree $index
cargo tree --offline --locked --target $target --manifest-path simulator/Cargo.toml
```
