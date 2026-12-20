param(
    [Parameter(Mandatory)][string]$OutputPath,
    [Parameter(Mandatory)][string]$UnicornDll,
    [string]$BuildCache
)
$ErrorActionPreference = 'Stop'
$output = [IO.Path]::GetFullPath($OutputPath)
if (Test-Path -LiteralPath $output) { throw "Output already exists: $output" }
$lib = (Resolve-Path -LiteralPath $UnicornDll).Path
if ((Get-FileHash -LiteralPath $lib -Algorithm SHA256).Hash -ne '010D85DCE84B8F6FFAEC3D5420F1B5F7768F859EB831BE574C7DA23E656EE8F1') {
    throw 'Use the verified Windows x64 Unicorn 2.1.4 library.'
}
$stage = Join-Path $env:TEMP ('accd-portable-' + [guid]::NewGuid().ToString('N'))
[IO.Directory]::CreateDirectory($stage) | Out-Null
$flags = $env:CARGO_ENCODED_RUSTFLAGS
$oldPath = $env:PATH
try {
    $package = Join-Path $stage 'package'
    $engine = Join-Path $package 'engine'
    [IO.Directory]::CreateDirectory($engine) | Out-Null
    $buildTarget = if ($BuildCache) { [IO.Path]::GetFullPath($BuildCache) } else { Join-Path $stage 'build' }
    $env:CARGO_ENCODED_RUSTFLAGS = "--remap-path-prefix=$env:USERPROFILE=/builder$([char]31)--remap-path-prefix=$PSScriptRoot=/app"
    # Cargo gives both bridge variants the same library name. Keep the
    # game build separate from the independent library in the app.
    $clientTarget = Join-Path $buildTarget 'rust-client'
    foreach ($item in @(
        @{ crate='rust-bridge'; bin='driver'; dest='engine/driver.exe' },
        @{ crate='rust-client'; bin='assetto-corsa-competizione-server-bots'; dest='Server Bots.exe' }
    )) {
        $crateTarget = Join-Path $buildTarget $item.crate
        & cargo build --locked --release --manifest-path (Join-Path $PSScriptRoot "$($item.crate)/Cargo.toml") --bin $item.bin --target-dir $crateTarget
        if ($LASTEXITCODE) { throw "Build failed for $($item.crate)." }
        Copy-Item -LiteralPath (Join-Path $crateTarget "release/$($item.bin).exe") -Destination (Join-Path $package $item.dest)
    }
    Copy-Item -LiteralPath $lib -Destination (Join-Path $engine 'unicorn.dll')
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'rust-bridge/UNICORN-COPYING.txt') -Destination $engine
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'Portable-Preview.txt') -Destination (Join-Path $package 'README.txt')
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'LICENSE') -Destination (Join-Path $package 'LICENSE.txt')
    & cargo run --quiet --locked --release --manifest-path (Join-Path $PSScriptRoot 'rust-client/Cargo.toml') --target-dir $clientTarget --example release_notices -- (Join-Path $package 'THIRD-PARTY.txt')
    if ($LASTEXITCODE) { throw 'Third-party notice generation failed.' }
    $env:PATH = "$env:SystemRoot\System32;$env:SystemRoot"
    foreach ($program in 'Server Bots.exe','engine/driver.exe') {
        $launch = Start-Process -FilePath (Join-Path $package $program) -WorkingDirectory $package -ArgumentList '--self-test' -WindowStyle Hidden -Wait -PassThru
        if ($launch.ExitCode -ne 0) { throw "Self-test failed for $program." }
    }
    $allowed = @('Server Bots.exe','README.txt','LICENSE.txt','THIRD-PARTY.txt','engine/driver.exe','engine/unicorn.dll','engine/UNICORN-COPYING.txt')
    $paths = Get-ChildItem -LiteralPath $package -File -Recurse -Force | ForEach-Object { $_.FullName.Substring($package.Length+1).Replace('\','/') }
    if (Compare-Object $allowed $paths) { throw 'Unexpected package contents.' }
    [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($output)) | Out-Null
    [IO.Compression.ZipFile]::CreateFromDirectory($package,$output)
    Get-FileHash -LiteralPath $output -Algorithm SHA256
} finally {
    $env:PATH = $oldPath
    $env:CARGO_ENCODED_RUSTFLAGS = $flags
    $parent = [IO.Path]::GetFullPath($env:TEMP).TrimEnd('\')
    $resolved = (Resolve-Path -LiteralPath $stage).Path
    if ((Split-Path -Parent $resolved) -eq $parent -and (Split-Path -Leaf $resolved) -match '^accd-portable-[0-9a-f]{32}$') {
        Remove-Item -LiteralPath $resolved -Recurse -Force
    }
}
